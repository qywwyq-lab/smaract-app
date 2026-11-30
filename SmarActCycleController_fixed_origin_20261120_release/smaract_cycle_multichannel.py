"""Single/dual-channel cycle controller. Reuses the validated legacy motion steps.

Each group is +x -> 0 -> -x -> 0. A group is not a separate experiment run.
No hardware is opened by importing this module or by --simulation-test.
"""
from __future__ import annotations

import csv
import ctypes
import json
import math
import os
import queue
import sys
import threading
import time
import traceback
from collections import deque
from dataclasses import asdict
from datetime import datetime
from pathlib import Path
from typing import Callable, Optional

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from smaract_cycle_controller import (
    EmergencyStop, LivePlot, MotionConfig, MotionRunner, PositionSample,
    SimulatedBackend, SmarActBackend, UserAbort, now_iso, write_svg_plot,
)

VERSION = "2026.11.20 固定起点版"
GROUP_FIELDS = [
    "channel", "group", "planned_groups", "started_at", "ended_at", "status",
    "start_position_um", "end_position_um", "displacement_um",
    "start_controller_position_um", "end_controller_position_um",
    "positive_return_position_um", "negative_return_position_um",
    "stop_position_um", "stop_controller_position_um", "reason",
]
EVENT_FIELDS = ["event_at", "event"] + GROUP_FIELDS
SAMPLE_FIELDS = list(PositionSample.__dataclass_fields__) + [
    "channel", "run_position_um", "zero_offset_um", "origin_source_position_um",
]


def base_directory() -> Path:
    return Path(sys.executable if getattr(sys, "frozen", False) else __file__).resolve().parent


def validate_configs(configs: list[MotionConfig]) -> None:
    if len(configs) not in (1, 2):
        raise ValueError("请选择一个或两个通道。")
    if len({c.channel for c in configs}) != len(configs):
        raise ValueError("双通道不能使用相同的 MCS2 通道号。")
    first = configs[0]
    for c in configs:
        if c.simulate != first.simulate or c.locator != first.locator or c.cycles != first.cycles:
            raise ValueError("两个通道须使用同一控制器、模拟模式和总组数。")
        if not isinstance(c.channel, int) or not 0 <= c.channel <= 127:
            raise ValueError("MCS2 通道号必须是 0～127 的整数（实际以控制器通道数为准）。")
        if not isinstance(c.cycles, int) or c.cycles <= 0:
            raise ValueError("总组数必须是正整数。")
        if not isinstance(c.save_every_cycles, int) or c.save_every_cycles < 1:
            raise ValueError("抽样间隔必须是正整数。")
        if c.save_mode not in ("all", "sample", "incident"):
            raise ValueError("不支持的保存方式。")
        for key, value in asdict(c).items():
            if isinstance(value, float) and (not math.isfinite(value) or value < 0):
                raise ValueError(f"通道 {c.channel}：{key} 必须是非负有限数字。")
        if min(c.x_um, c.move_velocity_um_s, c.return_velocity_um_s) <= 0:
            raise ValueError(f"通道 {c.channel}：移动距离和移动速度必须大于 0。")
        if c.max_abs_position_um <= 0:
            raise ValueError(f"通道 {c.channel}：离起点最远允许距离必须大于 0，不能用 0 关闭保护。")
        if c.max_actual_velocity_um_s <= 0:
            raise ValueError(f"通道 {c.channel}：实际速度保护值必须大于 0，不能用 0 关闭保护。")
        if c.final_error_um <= 0 or c.hold_error_um <= 0:
            raise ValueError(f"通道 {c.channel}：允许位置误差必须大于 0，不能用 0 关闭检查。")
        if c.final_error_um >= c.x_um or c.hold_error_um >= c.x_um:
            raise ValueError(f"通道 {c.channel}：允许位置误差必须小于单边移动距离。")
        if c.x_um + max(c.final_error_um, c.hold_error_um) > c.max_abs_position_um:
            raise ValueError(
                f"通道 {c.channel}：离起点最远允许距离必须覆盖移动距离和允许误差。"
            )
        if max(c.move_velocity_um_s, c.return_velocity_um_s) > c.max_actual_velocity_um_s:
            raise ValueError(f"通道 {c.channel}：设定速度不能超过反馈速度保护值。")
        if not 0.01 <= c.sample_interval_s <= 5:
            raise ValueError("采样间隔必须在 0.01～5 秒之间。")


class CsvStream:
    """Append-only CSV, BOM for Excel; flush on group transitions and each second."""
    def __init__(self, path: Path, fields: list[str]) -> None:
        self.file = path.open("w", encoding="utf-8-sig", newline="")
        self.writer = csv.DictWriter(self.file, fieldnames=fields, extrasaction="ignore")
        self.writer.writeheader()
        self.file.flush()
        self.last_flush = time.monotonic()

    def write(self, row: dict, force: bool = False) -> None:
        self.writer.writerow(row)
        if force or time.monotonic() - self.last_flush >= 1:
            self.flush()

    def flush(self) -> None:
        self.file.flush()
        self.last_flush = time.monotonic()

    def close(self) -> None:
        self.file.close()


class ChannelBackend:
    """一个通道只在任务开始时设零一次，之后始终使用同一个固定起点。"""
    def __init__(self, backend, session: "CycleSession") -> None:
        self.raw = backend
        self.session = session
        self.offset = 0.0
        self.origin_established = False
        self.origin_source_position_um: Optional[float] = None

    def __getattr__(self, name):
        attr = getattr(self.raw, name)
        if not callable(attr):
            return attr
        def call(*args, **kwargs):
            with self.session.io_lock:
                if name in ("move_abs",):
                    self.session.check_abort()
                return attr(*args, **kwargs)
        return call

    def zero(self) -> None:
        # 这个保护会阻止后续循环再次设零，避免把小回程误差变成新的起点。
        with self.session.io_lock:
            self.session.check_abort()
            if self.origin_established:
                raise RuntimeError("本次任务的固定起点已经建立，程序已阻止再次设零。")
            before = self.raw.get_position_um()
            self.raw.zero()
            self.origin_source_position_um = before
            self.origin_established = True
            self.offset = 0.0

    def snapshot(self) -> tuple[float, int, float]:
        with self.session.io_lock:
            position = self.raw.get_position_um()
            state = self.raw.get_state()
            # offset 保留在文件格式里以兼容旧数据，但固定起点版不会再累计设零量。
            return position, state, self.offset


class ChannelEvents:
    def __init__(self, session: "CycleSession", channel: int) -> None:
        self.session, self.channel = session, channel

    def put(self, item: dict) -> None:
        self.session.events.put({**item, "channel": self.channel})


class CycleSession(threading.Thread):
    """Open a single controller, preflight all channels, then run both workers."""
    def __init__(self, configs: list[MotionConfig], events: queue.Queue,
                 backend_factory: Optional[Callable] = None) -> None:
        super().__init__(daemon=True, name="cycle-session")
        validate_configs(configs)
        self.configs, self.events = configs, events
        self.backend_factory = backend_factory
        self.io_lock = threading.RLock()
        self.event_lock = threading.Lock()
        self.cancel_lock = threading.Lock()
        self.stop_failure_lock = threading.Lock()
        self.cancel = threading.Event()
        self.cancel_kind = ""
        self.cancel_reason = ""
        self.hard_stop_dispatched = False
        self.stop_failures: list[str] = []
        self.backends: dict[int, ChannelBackend] = {}
        self.runners: list[RecordedRunner] = []
        self.owner = None
        self.device_handle = None
        self.run_dir: Optional[Path] = None
        self.group_events: Optional[CsvStream] = None
        self.ready: dict[int, set[int]] = {}
        self.ready_condition = threading.Condition()
        self.stop_threads: list[threading.Thread] = []
        self.started_at = now_iso()
        self.started_monotonic = time.monotonic()
        self.results: dict[int, dict] = {}

    def check_abort(self) -> None:
        if self.cancel.is_set():
            if self.cancel_kind == "已停止":
                raise UserAbort(self.cancel_reason)
            raise EmergencyStop(self.cancel_reason)

    def request_stop(self, reason="用户停止全部循环", emergency=False) -> None:
        self.cancel_run("紧急停止" if emergency else "已停止", reason, emergency=emergency)

    def cancel_run(self, kind: str, reason: str, emergency: Optional[bool] = None) -> None:
        # 硬件故障、保存故障和“紧急停止”都使用厂家规定的两次 Stop 硬停止。
        hard_stop = (kind not in ("已停止", "完成")) if emergency is None else emergency
        with self.cancel_lock:
            first_request = not self.cancel.is_set()
            if first_request:
                self.cancel_kind, self.cancel_reason = kind, reason
                self.cancel.set()
                self.events.put({"type": "alert", "status": kind, "message": reason})
            elif hard_stop and self.cancel_kind == "已停止":
                # 普通停止尚未结束时，用户仍可升级为真正的紧急硬停止。
                self.cancel_kind, self.cancel_reason = kind, reason
                self.events.put({"type": "alert", "status": kind, "message": reason})
            should_dispatch = first_request or (hard_stop and not self.hard_stop_dispatched)
            if should_dispatch:
                if hard_stop:
                    self.hard_stop_dispatched = True
                # 停止设备可能需要等待控制器回应，所以另开线程，不让界面卡住。
                stopper = threading.Thread(
                    target=self.stop_all,
                    kwargs={"emergency": hard_stop},
                    daemon=True,
                    name="cycle-emergency-stop" if hard_stop else "cycle-stop",
                )
                self.stop_threads.append(stopper)
                stopper.start()
        with self.ready_condition:
            self.ready_condition.notify_all()

    def _record_stop_failure(self, message: str) -> None:
        with self.stop_failure_lock:
            if message not in self.stop_failures:
                self.stop_failures.append(message)

    def _confirm_hold_released(self, raw, channel: int) -> None:
        # 先让正常减速结束；如果设备已经静止但仍在保持，再补一次 Stop 退出保持。
        deadline = time.monotonic() + 2.0
        second_stop_sent = False
        while True:
            # 每次只在读写控制器的短暂瞬间加锁，不能阻塞另一个通道的紧急停止命令。
            with self.io_lock:
                state = raw.get_state()
            moving = raw.is_moving(state)
            holding = raw.is_closed_loop_active(state)
            if not moving and not holding:
                return
            if not moving and holding and not second_stop_sent:
                with self.io_lock:
                    raw.stop()
                second_stop_sent = True
            if time.monotonic() >= deadline:
                raise RuntimeError(f"通道 {channel} 发送停止命令后仍在运动或主动保持位置")
            time.sleep(0.05)

    def stop_all(self, emergency: bool = False) -> list[str]:
        failures = []
        issued = []
        # 先把停止命令发给所有通道，再逐个确认；不能让后一个通道等前一个通道两秒。
        with self.io_lock:
            for channel, backend in self.backends.items():
                try:
                    # 紧急路径明确执行两次 Stop；普通路径先正常减速停止。
                    if emergency:
                        backend.raw.emergency_stop()
                    else:
                        backend.raw.stop()
                    issued.append((channel, backend.raw))
                except Exception as exc:
                    message = f"通道 {channel} 停止或释放位置保持失败：{exc}"
                    failures.append(message)
                    self._record_stop_failure(message)
                    self.events.put({"type": "log", "channel": channel,
                                     "message": f"[{now_iso()}] {message}"})
        # 所有通道都已经收到停止命令后，再读取状态确认保持是否真正解除。
        for channel, raw in issued:
            try:
                self._confirm_hold_released(raw, channel)
            except Exception as exc:
                message = f"通道 {channel} 停止或释放位置保持失败：{exc}"
                failures.append(message)
                self._record_stop_failure(message)
                self.events.put({"type": "log", "channel": channel,
                                 "message": f"[{now_iso()}] {message}"})
        return failures

    def log(self, message: str, channel=None) -> None:
        line = f"[{now_iso()}] " + (f"[通道 {channel}] " if channel is not None else "") + message
        self.events.put({"type": "log", "channel": channel, "message": line})
        if self.run_dir:
            with self.event_lock:
                with (self.run_dir / "run.log").open("a", encoding="utf-8") as output:
                    output.write(line + "\n")

    def record_event(self, event: str, row: dict) -> None:
        with self.event_lock:
            if self.group_events:
                self.group_events.write({"event_at": now_iso(), "event": event, **row}, force=True)
        self.events.put({"type": "group", "channel": row["channel"], "event": event, "row": dict(row)})

    def wait_for_group(self, runner: "RecordedRunner", group: int) -> None:
        with self.ready_condition:
            self.ready.setdefault(group, set()).add(runner.config.channel)
            self.ready_condition.notify_all()
        while True:
            self.check_abort()
            with self.ready_condition:
                if len(self.ready[group]) == len(self.configs):
                    return
                self.ready_condition.wait(timeout=runner.config.sample_interval_s)
            sample = runner._sample(max(0, group - 1), "等待另一通道完成本组", 0.0)
            runner._common_safety(sample, 0.0)
            runner._check_stationary_error(sample, 0.0)

    def _open_channels(self) -> None:
        cfg = self.configs[0]
        if cfg.simulate:
            for config in self.configs:
                self.check_abort()
                raw = self.backend_factory(config) if self.backend_factory else SimulatedBackend()
                raw.open()
                self.backends[config.channel] = ChannelBackend(raw, self)
            return
        self.owner = SmarActBackend(cfg.locator, cfg.channel)
        ctl = self.owner.ctl
        locator = cfg.locator.strip()
        if not locator or locator.lower() == "auto":
            devices = self.owner.find_devices()
            if not devices:
                raise RuntimeError("未找到 MCS2，请检查电源、连接与驱动。")
            locator = devices[0]
        self.device_handle = ctl.Open(locator)
        # All selected channels must pass before any configuration or movement.
        for config in self.configs:
            self.check_abort()
            raw = SmarActBackend(locator, config.channel)
            raw.handle = self.device_handle
            raw._preflight_channel()
            state = raw.get_state()
            if state & (int(ctl.ChannelState.ACTIVELY_MOVING) | int(ctl.ChannelState.REFERENCING)
                        | int(ctl.ChannelState.CALIBRATING)):
                raise RuntimeError(f"通道 {config.channel} 正在运动或寻零，请停止其他控制软件后再启动。")
            # 上次程序若异常退出，控制器可能仍在保持旧位置；必须先关闭它才能建立新起点。
            if raw.is_closed_loop_active(state):
                self.log("发现上一次运行留下的位置保持，正在先安全关闭。", config.channel)
                raw.stop()
                self._confirm_hold_released(raw, config.channel)
                self.log("上一次运行留下的位置保持已关闭，可以建立本次固定起点。", config.channel)
            self.backends[config.channel] = ChannelBackend(raw, self)
        for config in self.configs:
            self.check_abort()
            backend = self.backends[config.channel]
            backend.raw._configure_channel(config.continuous_hold)
            hold_text = getattr(backend.raw, "hold_mode_text", "到位保持设置已完成")
            self.log(f"通道 {config.channel}：{hold_text}")
        self.log(f"控制器已连接：{locator}，通道 {list(self.backends)}")

    def run(self) -> None:
        status = "完成"
        final_message = "所有循环组已完成。"
        try:
            root = Path(self.configs[0].output_dir).expanduser()
            root.mkdir(parents=True, exist_ok=True)
            self.run_dir = root / ("run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
            self.run_dir.mkdir()
            self.group_events = CsvStream(self.run_dir / "group_events.csv", EVENT_FIELDS)
            self._write_summary("运行中", "")
            self.events.put({"type": "session_started", "run_dir": str(self.run_dir)})
            self.log(f"启动 {'双通道' if len(self.configs) == 2 else '单通道'}循环，共 {self.configs[0].cycles} 组。")
            self.check_abort()
            with self.io_lock:
                self._open_channels()
            self.check_abort()
            # Create all output streams first; an unwritable path must not start movement.
            for config in self.configs:
                runner = RecordedRunner(config, self, self.backends[config.channel])
                self.runners.append(runner)
                runner.prepare_files()
            for runner in self.runners:
                runner.start()
            for runner in self.runners:
                runner.join()
            if self.cancel.is_set():
                status, final_message = self.cancel_kind, self.cancel_reason
        except (UserAbort, EmergencyStop) as exc:
            status = self.cancel_kind or "已停止"
            final_message = str(exc)
        except Exception as exc:
            status, final_message = "异常停止", str(exc)
            self.cancel_run(status, final_message)
            try:
                self.log(traceback.format_exc())
            except Exception:
                pass
        finally:
            for runner in self.runners:
                if runner.is_alive():
                    runner.join()
            # 运行结束前关闭持续保持；异常或紧急停止时明确使用硬停止。
            self.stop_all(emergency=status not in ("完成", "已停止"))
            for stopper in self.stop_threads:
                stopper.join()
            if self.stop_failures:
                status = "异常停止"
                final_message = "；".join(self.stop_failures) + "；请检查控制器状态，必要时断开设备电源。"
            with self.io_lock:
                if self.device_handle is not None:
                    try:
                        self.owner.ctl.Close(self.device_handle)
                    except Exception as exc:
                        status, final_message = "异常停止", f"关闭设备失败：{exc}"
                    self.device_handle = None
                else:
                    for backend in self.backends.values():
                        try:
                            backend.raw.close()
                        except Exception:
                            pass
            for runner in self.runners:
                runner.close_files()
            try:
                if self.group_events:
                    self.group_events.close()
                self._write_summary(status, final_message)
                self.log(f"{status}：{final_message}")
            except Exception as exc:
                status, final_message = "保存失败", f"保存最终记录失败：{exc}；{final_message}"
            self.events.put({"type": "session_done", "status": status, "message": final_message,
                             "run_dir": str(self.run_dir or ""), "results": self.results})

    def _write_summary(self, status: str, reason: str) -> None:
        if self.run_dir:
            data = {"version": VERSION, "status": status, "reason": reason,
                    "started_at": self.started_at, "ended_at": now_iso() if status != "运行中" else None,
                    "planned_groups": self.configs[0].cycles,
                    "channel_results": self.results, "configs": [asdict(c) for c in self.configs],
                    "position_definition": "本次运行开始时只建立一次固定起点；之后每组都使用同一个零点，run_position_um 是相对该固定起点的位置",
                    "position_hold": "到位后主动保持由软件自动开启；用户停止或运行结束时关闭"}
            with (self.run_dir / "summary.json").open("w", encoding="utf-8") as f:
                json.dump(data, f, ensure_ascii=False, indent=2)


class RecordedRunner(MotionRunner):
    """Reuse move/hold/safety logic; persist groups and position before every zero."""
    def __init__(self, config, session, backend) -> None:
        super().__init__(config, ChannelEvents(session, config.channel))
        self.session = session
        self.backend = backend
        self.start_monotonic = session.started_monotonic
        self.samples = deque(maxlen=3000)
        self.cycle_samples = deque(maxlen=3000)
        self.group_row = None
        self.sample_count = 0
        self.completed_groups = 0
        self.last_group = None
        self.sample_csv = None
        self.summary_csv = None
        self.group_csv = None
        self.group_csv_path = None
        self.group_selected = False
        self.status = "准备中"

    def prepare_files(self) -> None:
        self.run_dir = self.session.run_dir / f"channel_{self.config.channel}"
        (self.run_dir / "cycles").mkdir(parents=True)
        (self.run_dir / "incidents").mkdir()
        self.log_path = self.run_dir / "run.log"
        self.sample_csv = CsvStream(self.run_dir / "run_positions.csv", SAMPLE_FIELDS)
        self.summary_csv = CsvStream(self.run_dir / "cycle_summary.csv", GROUP_FIELDS)

    def close_files(self) -> None:
        for name in ("group_csv", "sample_csv", "summary_csv"):
            stream = getattr(self, name)
            if stream:
                stream.close()
                setattr(self, name, None)

    def _check_abort(self) -> None:
        self.session.check_abort()

    def _log(self, message: str) -> None:
        self.session.log(message, self.config.channel)
        if self.log_path:
            with self.log_path.open("a", encoding="utf-8") as output:
                output.write(f"[{now_iso()}] {message}\n")

    def _sample(self, cycle, phase, target_um, note="") -> PositionSample:
        self._check_abort()
        position, state, offset = self.backend.snapshot()
        stamp = time.monotonic()
        # Keep the previous baseline until there is a meaningful sample interval.
        # Reset this baseline after coordinate writes; those are not physical motion.
        if self.prev_sample_t is None:
            velocity = 0.0
            self.prev_sample_t, self.prev_sample_pos = stamp, position
        elif stamp - self.prev_sample_t >= max(0.005, self.config.sample_interval_s * 0.5):
            velocity = (position - self.prev_sample_pos) / (stamp - self.prev_sample_t)
            self.prev_sample_t, self.prev_sample_pos = stamp, position
            self.prev_velocity_um_s = velocity
        else:
            velocity = self.prev_velocity_um_s
        sample = PositionSample(now_iso(), stamp - self.start_monotonic, cycle, phase, target_um,
                                position, velocity, state, self.backend.state_text(state), note)
        row = {**asdict(sample), "channel": self.config.channel,
               "run_position_um": position, "zero_offset_um": offset,
               "origin_source_position_um": self.backend.origin_source_position_um}
        self.sample_csv.write(row)
        if self.group_csv:
            self.group_csv.write(row)
        self.samples.append(sample)
        self.cycle_samples.append(sample)
        self.sample_count += 1
        self.ui_queue.put({"type": "sample", "sample": sample, "run_position_um": position})
        self._post_status(cycle, phase, position, velocity, sample.state_text)
        return sample

    def _record_return_position(self, cycle: int, direction: str) -> None:
        # 回程完成后再读一次位置；这里只记录，不再把当前位置重新设为零。
        sample = self._sample(cycle, f"{direction}回到固定起点后记录", 0.0,
                              "固定起点版：记录回程位置，不重新设零")
        self._common_safety(sample, 0.0)
        self._check_stationary_error(sample, 0.0)
        if self.group_row is not None:
            if direction == "正向":
                self.group_row["positive_return_position_um"] = sample.position_um
            if direction == "反向":
                self.group_row["negative_return_position_um"] = sample.position_um
                self.group_row["end_controller_position_um"] = sample.position_um
                self.group_row["end_position_um"] = sample.position_um
                self.group_row["displacement_um"] = self.group_row["end_position_um"] - self.group_row["start_position_um"]
                self.session.record_event("循环后位置", self.group_row)
        self._log(f"第 {cycle} 组{direction}回程位置 {sample.position_um:.6f} μm（相对本次固定起点）")

    def _begin_group(self, cycle: int) -> None:
        self.current_cycle = cycle
        self.cycle_samples.clear()
        self.group_selected = self.config.save_mode == "all" or (self.config.save_mode == "sample" and
                   (cycle in (1, self.config.cycles) or cycle % self.config.save_every_cycles == 0))
        self.group_csv_path = self.run_dir / f"cycle_{cycle:04d}_in_progress.csv"
        self.group_csv = CsvStream(self.group_csv_path, SAMPLE_FIELDS)
        sample = self._sample(cycle, "循环开始", 0.0)
        self.group_row = dict.fromkeys(GROUP_FIELDS, "")
        self.group_row.update(channel=self.config.channel, group=cycle, planned_groups=self.config.cycles,
                              started_at=sample.timestamp, status="运行中",
                              start_position_um=sample.position_um,
                              start_controller_position_um=sample.position_um)
        self.session.record_event("开始", self.group_row)
        self.sample_csv.flush()
        self._log(f"第 {cycle}/{self.config.cycles} 组开始；开始时间 {sample.timestamp}；起始位置 {self.group_row['start_position_um']:.6f} μm（相对固定起点）")

    def _finish_group(self, status: str, reason="") -> None:
        if self.group_row is None:
            return
        row = self.group_row
        row.update(ended_at=now_iso(), status=status, reason=reason)
        if status != "完成":
            # This is the actual observed STOP position, never fabricated as end/zero.
            try:
                pos, _, offset = self.backend.snapshot()
                row.update(stop_position_um=pos + offset, stop_controller_position_um=pos)
            except Exception as exc:
                row["reason"] += f"；停止后位置不可读：{exc}"
        self.summary_csv.write(row, force=True)
        self.sample_csv.flush()
        self.session.record_event("完成" if status == "完成" else "停止", row)
        # 汇总记录写完后立刻把本组标记为已处理；即使后面的图表保存失败，也不会重复写第二行。
        if status == "完成":
            self.completed_groups += 1
        self.last_group = dict(row)
        self.group_row = None
        if self.group_csv:
            self.group_csv.close()
            self.group_csv = None
            if self.group_selected or status != "完成":
                folder = self.run_dir / ("cycles" if status == "完成" else "incidents")
                name = f"cycle_{self.current_cycle:04d}"
                self.group_csv_path.replace(folder / (name + ".csv"))
                write_svg_plot(folder / (name + ".svg"), self.cycle_samples,
                               f"Channel {self.config.channel} / group {self.current_cycle} (last 3000 samples)")
            else:
                self.group_csv_path.unlink()
        self._log(f"第 {self.current_cycle}/{self.config.cycles} 组{status}；循环后位置 {row['end_position_um']} μm；{reason}")

    def run(self) -> None:
        reason = ""
        try:
            self.status = "运行中"
            self._log("配置：" + json.dumps(asdict(self.config), ensure_ascii=False))
            # 每个通道在任何循环开始前只建立一次固定起点。
            self._establish_fixed_origin()
            for cycle in range(1, self.config.cycles + 1):
                self.session.wait_for_group(self, cycle)
                self._begin_group(cycle)
                self._run_one_cycle(cycle)
                self._finish_group("完成")
                if cycle < self.config.cycles:
                    self._wait_interruptible(self.config.cycle_delay_s, cycle, "循环间隔", 0.0)
            # 最后一组先完成的通道继续监测并保持在固定起点，直到另一通道也完成。
            self.session.wait_for_group(self, self.config.cycles + 1)
            self.status = "完成"
        except UserAbort as exc:
            self.status, reason = "已停止", str(exc)
        except Exception as exc:
            reason = str(exc)
            if not self.session.cancel.is_set():
                self.session.cancel_run("异常停止", f"通道 {self.config.channel} 第 {self.current_cycle} 组：{reason}")
            self.status = self.session.cancel_kind or "异常停止"
            try:
                self._log(traceback.format_exc())
            except Exception:
                pass
        finally:
            try:
                if self.status != "完成":
                    self._finish_group(self.status, reason)
                    incident_path = self.run_dir / "incidents" / "incident.log"
                    incident_path.write_text(f"[{now_iso()}] 第 {self.current_cycle} 组，{self.status}\n{reason}\n", encoding="utf-8")
                write_svg_plot(self.run_dir / "run_overview.svg", self.samples,
                               f"Channel {self.config.channel} (last 3000 samples)")
            except Exception as exc:
                self.status, reason = "保存失败", str(exc)
                self.session.cancel_run(self.status, f"通道 {self.config.channel} 保存失败：{exc}")
            finally:
                self.close_files()
                result = {"status": self.status, "reason": reason, "completed_groups": self.completed_groups,
                          "last_group": self.current_cycle, "sample_count": self.sample_count,
                          "fixed_origin_source_um": self.origin_source_position_um}
                self.session.results[self.config.channel] = result
                try:
                    (self.run_dir / "summary.json").write_text(json.dumps(
                        {**result, "config": asdict(self.config)}, ensure_ascii=False, indent=2), encoding="utf-8")
                except Exception as exc:
                    self.session.cancel_run("保存失败", str(exc))
                self.ui_queue.put({"type": "channel_done", **result})


def configure_dpi() -> None:
    if sys.platform == "win32":
        try:
            ctypes.windll.shcore.SetProcessDpiAwareness(1)
        except Exception:
            pass


class ScrollArea(ttk.Frame):
    """Window-local wheel bindings work over all descendant widgets."""
    def __init__(self, parent, minimum_width=0):
        super().__init__(parent)
        self.minimum_width = minimum_width
        self.canvas = tk.Canvas(self, highlightthickness=0, background="#f3f5f8", width=1, height=1)
        self.body = ttk.Frame(self.canvas, padding=8)
        self.window = self.canvas.create_window(0, 0, anchor="nw", window=self.body)
        self.vertical = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.horizontal = ttk.Scrollbar(self, orient="horizontal", command=self.canvas.xview)
        self.canvas.configure(yscrollcommand=self.vertical.set, xscrollcommand=self.horizontal.set)
        self.canvas.grid(row=0, column=0, sticky="nsew")
        self.vertical.grid(row=0, column=1, sticky="ns")
        self.horizontal.grid(row=1, column=0, sticky="ew")
        self.rowconfigure(0, weight=1)
        self.columnconfigure(0, weight=1)
        self.body.bind("<Configure>", self._body_size)
        self.canvas.bind("<Configure>", self._resize)

    def _resize(self, event):
        self.canvas.itemconfigure(self.window, width=max(event.width, self.minimum_width))
        self._body_size()

    def _body_size(self, _event=None):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def contains(self, widget):
        while widget is not None:
            if widget is self:
                return True
            widget = getattr(widget, "master", None)
        return False


def scrolled_text(parent, height=8):
    frame = ttk.Frame(parent)
    frame.rowconfigure(0, weight=1)
    frame.columnconfigure(0, weight=1)
    text = tk.Text(frame, height=height, width=1, wrap="word", state="disabled",
                   font=("Microsoft YaHei UI", 9))
    bar = ttk.Scrollbar(frame, command=text.yview)
    text.configure(yscrollcommand=bar.set)
    text.grid(row=0, column=0, sticky="nsew")
    bar.grid(row=0, column=1, sticky="ns")
    return frame, text


class MonitorPanel(ttk.LabelFrame):
    def __init__(self, parent, index):
        super().__init__(parent, text=f"通道 {index + 1}", padding=8)
        self.columnconfigure(0, weight=1)
        self.values = {name: tk.StringVar(value="—") for name in
                       ("group", "started", "position", "target", "error", "speed", "phase", "before", "after", "last")}
        self.samples = deque(maxlen=2000)
        self.dirty = False
        self.current_group = 0
        self.last_completed = 0
        self.last_row = None
        self.row_ids = deque()
        self.table_row_for = {}
        summary = ttk.Frame(self)
        summary.grid(row=0, column=0, sticky="ew")
        summary.columnconfigure(1, weight=1)
        labels = [("group", "循环进度"), ("started", "本组开始"), ("position", "相对固定起点的位置（μm）"),
                  ("target", "本阶段目标位置（μm）"), ("error", "当前位置与目标相差（μm）"),
                  ("speed", "实际反馈速度（μm/s）"),
                  ("phase", "运行阶段"), ("before", "本组循环前（μm）"),
                  ("after", "本组循环后（μm）"), ("last", "上一组循环后（μm）")]
        for row, (key, label) in enumerate(labels):
            ttk.Label(summary, text=label).grid(row=row, column=0, sticky="nw", pady=2)
            widget = ttk.Label(summary, textvariable=self.values[key], wraplength=240,
                               foreground="#1d4ed8" if key == "position" else "#182230",
                               font=("Segoe UI", 17, "bold") if key == "position" else ("Microsoft YaHei UI", 9))
            widget.grid(row=row, column=1, sticky="ew", padx=(8, 0), pady=2)
            if key == "phase":
                self.phase_label = widget
        self.plot = LivePlot(self)
        self.plot.configure(width=1, height=180)
        self.plot.grid(row=1, column=0, sticky="ew", pady=(8, 6))
        ttk.Label(self, text="蓝线：相对本次固定起点的位置；红线：本阶段目标。整次运行不会重新设零。",
                  wraplength=370).grid(row=2, column=0, sticky="w")
        table_host = ttk.Frame(self)
        table_host.grid(row=3, column=0, sticky="ew", pady=(6, 0))
        table_host.columnconfigure(0, weight=1)
        self.table = ttk.Treeview(table_host, columns=("group", "time", "before", "after", "status"),
                                  show="headings", height=5)
        for key, title, width in (("group", "组", 45), ("time", "开始时间", 96),
                                   ("before", "循环前 μm", 100), ("after", "循环后 μm", 100),
                                   ("status", "状态", 86)):
            self.table.heading(key, text=title)
            self.table.column(key, width=width, minwidth=40, stretch=True)
        self.table.grid(row=0, column=0, sticky="ew")
        yscroll = ttk.Scrollbar(table_host, command=self.table.yview)
        yscroll.grid(row=0, column=1, sticky="ns")
        xscroll = ttk.Scrollbar(table_host, orient="horizontal", command=self.table.xview)
        xscroll.grid(row=1, column=0, sticky="ew")
        self.table.configure(yscrollcommand=yscroll.set, xscrollcommand=xscroll.set)

    def reset(self, channel):
        self.configure(text=f"MCS2 通道 {channel}")
        self.current_group = self.last_completed = 0
        self.last_row = None
        self.samples.clear()
        self.table.delete(*self.table.get_children())
        self.row_ids.clear()
        self.table_row_for.clear()
        for value in self.values.values():
            value.set("—")
        self.phase_label.configure(foreground="#182230")
        self.plot.set_samples([])

    @staticmethod
    def number(value):
        return f"{value:.6f}" if isinstance(value, (int, float)) else "—"

    def group_event(self, event, row):
        group = row["group"]
        self.current_group = group
        self.last_row = row
        self.values["group"].set(f"第 {group} / {row['planned_groups']} 组 · {row['status']}")
        self.values["started"].set(row["started_at"].replace("T", " "))
        self.values["before"].set(self.number(row["start_position_um"]))
        self.values["after"].set(self.number(row["end_position_um"]))
        if event == "开始":
            if self.last_completed:
                self.values["last"].set(f"第 {self.last_completed} 组：{self.last_completed_position}")
        if event == "完成":
            self.last_completed = group
            self.last_completed_position = self.number(row["end_position_um"])
        if event == "停止":
            self.values["phase"].set(f"{row['status']}：{row['reason']}")
            self.values["after"].set("未完成；停止位置 " + self.number(row["stop_position_um"]))
            self.phase_label.configure(foreground="#b42318")
        values = (group, row["started_at"].split("T")[-1], self.number(row["start_position_um"]),
                  self.number(row["end_position_um"]), row["status"])
        if group in self.table_row_for:
            item = self.table_row_for[group]
            self.table.item(item, values=values)
        else:
            item = self.table.insert("", "end", values=values)
            self.table_row_for[group] = item
            self.row_ids.append((group, item))
        while len(self.row_ids) > 200:
            old_group, old_item = self.row_ids.popleft()
            self.table.delete(old_item)
            self.table_row_for.pop(old_group, None)
        self.table.see(item)


class CycleApp(tk.Tk):
    SAVE_MODES = {"每组另存": "all", "抽样另存": "sample", "仅全量及异常": "incident"}
    BASIC_MOTION_FIELDS = [
        ("x_um", "从起点向一侧移动的距离（μm）", "100"),
        ("move_velocity_um_s", "移动速度（μm/s）", "50"),
        ("dwell_s", "到达正端点或负端点后停留（秒）", "1"),
        ("positive_negative_delay_s", "回到起点后，换方向前等待（秒）", "8"),
        ("cycle_delay_s", "完成一组后等待（秒）", "8"),
        ("max_abs_position_um", "离本次起点最远允许距离（μm）", "250"),
        ("max_actual_velocity_um_s", "实际速度超过此值就停止（μm/s）", "200"),
        ("final_error_um", "到达或保持位置允许相差（μm）", "0.5"),
    ]

    def __init__(self):
        super().__init__()
        self.title(f"SmarAct 循环位移控制 · 单/双通道 · {VERSION}")
        self.session = None
        self.events = queue.Queue()
        self.active_panels = {}
        self.last_run_dir = ""
        self.closing = False
        self.scanning = False
        self.dialogs = True
        self.show_advanced = tk.BooleanVar(value=False)
        self.inputs = []
        self.style = ttk.Style(self)
        try:
            self.style.theme_use("vista")
        except tk.TclError:
            pass
        self.option_add("*Font", ("Microsoft YaHei UI", 9))
        self.style.configure("TButton", padding=(10, 5))
        self.style.configure("Stop.TButton", foreground="#b42318")
        self._geometry()
        self.rowconfigure(1, weight=1)
        self.columnconfigure(0, weight=1)
        self.mode = tk.StringVar(value="单通道")
        self.simulate = tk.BooleanVar(value=False)
        self.locator = tk.StringVar(value="usb:ix:0")
        self.total = tk.StringVar(value="10")
        self.sample_interval = tk.StringVar(value="0.05")
        self.save_mode = tk.StringVar(value="抽样另存")
        self.save_every = tk.StringVar(value="5")
        self.output_dir = tk.StringVar(value=str(base_directory() / "MCS2_cycle_runs"))
        self.status = tk.StringVar(value="待机 · 请先在“参数设置”中确认通道与循环参数")
        self._build()
        self.protocol("WM_DELETE_WINDOW", self._close)
        self.bind("<F11>", lambda _e: self.attributes("-fullscreen", not self.attributes("-fullscreen")))
        self.bind("<Escape>", lambda _e: self.attributes("-fullscreen", False))
        self.bind("<MouseWheel>", self._wheel, add="+")
        self.poll_id = self.after(80, self._poll)

    def destroy(self):
        if getattr(self, "poll_id", None):
            self.after_cancel(self.poll_id)
            self.poll_id = None
        super().destroy()

    def _geometry(self):
        w, h = self.winfo_screenwidth(), self.winfo_screenheight()
        x, y = 0, 0
        if sys.platform == "win32":
            from ctypes import wintypes
            rect = wintypes.RECT()
            if ctypes.windll.user32.SystemParametersInfoW(48, 0, ctypes.byref(rect), 0):
                x, y, w, h = rect.left, rect.top, rect.right - rect.left, rect.bottom - rect.top
        width, height = min(1320, int(w * .93)), min(900, max(360, h - 90))
        self.geometry(f"{width}x{height}+{x + (w-width)//2}+{y + 20}")
        self.minsize(min(640, w), min(380, max(300, h - 80)))

    def _input(self, widget):
        self.inputs.append(widget)
        return widget

    def _entry(self, parent, label, var, row):
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=3)
        widget = self._input(ttk.Entry(parent, textvariable=var, width=12))
        widget.grid(row=row, column=1, sticky="ew", padx=(10, 0), pady=3)
        return widget

    def _build(self):
        header = ttk.Frame(self, padding=(10, 6))
        header.grid(row=0, column=0, sticky="ew")
        header.columnconfigure(3, weight=1)
        ttk.Label(header, text="循环位移控制", font=("Microsoft YaHei UI", 13, "bold")).grid(row=0, column=0, padx=(0, 16))
        self.mode_box = self._input(ttk.Combobox(header, textvariable=self.mode, values=("单通道", "双通道"), width=8, state="readonly"))
        self.mode_box.grid(row=0, column=1)
        self.mode_box.bind("<<ComboboxSelected>>", self._mode_changed)
        self._input(ttk.Checkbutton(header, text="演示模式（不会控制位移台）", variable=self.simulate)).grid(row=0, column=2, padx=14)
        self.header_hint = ttk.Label(header, text="固定起点 · 一组 = +距离 → 起点 → −距离 → 起点", foreground="#475467")
        self.header_hint.grid(row=0, column=3, sticky="e")
        header.bind("<Configure>", self._layout_header)
        self.tabs = ttk.Notebook(self)
        self.tabs.grid(row=1, column=0, sticky="nsew", padx=8)
        self.monitor = ScrollArea(self.tabs)
        self.settings = ScrollArea(self.tabs)
        log_frame, self.log_text = scrolled_text(self.tabs)
        self.tabs.add(self.monitor, text="  运行监控  ")
        self.tabs.add(self.settings, text="  参数设置  ")
        self.tabs.add(log_frame, text="  运行日志  ")
        self.monitors = [MonitorPanel(self.monitor.body, i) for i in range(2)]
        self.monitor.body.columnconfigure(0, weight=1, uniform="panels")
        self.monitor.body.columnconfigure(1, weight=1, uniform="panels")
        self._settings_ui()
        footer = ttk.Frame(self, padding=(10, 6))
        footer.grid(row=2, column=0, sticky="ew")
        footer.columnconfigure(0, weight=1)
        self.status_label = ttk.Label(footer, textvariable=self.status, wraplength=600)
        self.status_label.grid(row=0, column=0, sticky="w", columnspan=4, pady=(0, 5))
        footer.bind("<Configure>", lambda event: self.status_label.configure(wraplength=max(250, event.width-30)))
        self.start_button = ttk.Button(footer, text="开始循环", command=self._start)
        self.stop_button = ttk.Button(footer, text="停止全部", command=self._stop, state="disabled")
        self.emergency_button = ttk.Button(footer, text="紧急停止", style="Stop.TButton", command=lambda: self._stop(True), state="disabled")
        self.folder_button = ttk.Button(footer, text="打开数据目录", command=self._open_folder)
        self.start_button.grid(row=1, column=0, sticky="w")
        self.stop_button.grid(row=1, column=1, padx=6)
        self.emergency_button.grid(row=1, column=2, padx=(0, 6))
        self.folder_button.grid(row=1, column=3)
        footer.bind("<Configure>", self._layout_footer, add="+")
        self._mode_changed()

    def _layout_header(self, event):
        # 窄屏时隐藏右侧的重复说明，保留模式、演示开关和全部操作按钮。
        if event.width < 900:
            self.header_hint.grid_remove()
        else:
            self.header_hint.grid()

    def _settings_ui(self):
        body = self.settings.body
        body.columnconfigure(0, weight=1)
        common = ttk.LabelFrame(body, text="设备与保存（两个通道共用）", padding=10)
        common.grid(row=0, column=0, sticky="ew")
        common.columnconfigure(1, weight=1)
        self._entry(common, "设备定位符", self.locator, 0)
        self.scan_button = ttk.Button(common, text="扫描设备", command=self._scan)
        self.scan_button.grid(row=0, column=2, padx=6)
        self._entry(common, "循环总组数", self.total, 1)
        self._entry(common, "保存目录", self.output_dir, 2)
        self._input(ttk.Button(common, text="选择目录", command=self._choose_folder)).grid(row=2, column=2, padx=6)
        ttk.Label(common, text="固定起点：点击开始后在当前位置建立一次，整次运行不再改零点。\n"
                  "到位后主动保持：已自动开启，控制器会继续根据位置反馈纠正；无需填写 HOLD_TIME。\n"
                  "回程速度自动与移动速度相同，运行位置、每组起止和错误日志都会自动保存。\n"
                  "普通停止会先减速；红色紧急停止会立即硬停止。三项保护值都不能填 0。",
                  wraplength=720, foreground="#344054").grid(row=3, column=0, columnspan=3, sticky="w", pady=(8, 4))
        self.advanced_button = self._input(ttk.Checkbutton(
            common, text="显示高级数据保存设置（一般不用改）",
            variable=self.show_advanced, command=self._toggle_advanced,
        ))
        self.advanced_button.grid(row=4, column=0, columnspan=3, sticky="w", pady=(4, 0))
        self.advanced_common = ttk.LabelFrame(common, text="高级数据保存设置", padding=8)
        self.advanced_common.columnconfigure(1, weight=1)
        self._entry(self.advanced_common, "位置读取与记录间隔（秒）", self.sample_interval, 0)
        ttk.Label(self.advanced_common, text="额外生成单组 CSV / 图表").grid(row=1, column=0, sticky="w")
        self._input(ttk.Combobox(self.advanced_common, textvariable=self.save_mode, values=list(self.SAVE_MODES),
                                 width=15, state="readonly")).grid(row=1, column=1, sticky="ew", padx=(10, 0))
        self._entry(self.advanced_common, "每隔几组额外生成图表", self.save_every, 2)
        ttk.Label(self.advanced_common,
                  text="自动保护：连续 5 秒位置变化不到 0.02 μm 时停止。0.02 μm 只是判断是否卡住，不是移动步长或定位精度。",
                  wraplength=680).grid(row=3, column=0, columnspan=2, sticky="w", pady=(6, 0))
        channels = ttk.Frame(body)
        channels.grid(row=1, column=0, sticky="ew", pady=10)
        for col in range(2):
            channels.columnconfigure(col, weight=1, uniform="settings")
        self.channel_fields = []
        self.channel_boxes = []
        for index in range(2):
            box = ttk.LabelFrame(channels, text="左侧通道" if index == 0 else "右侧通道", padding=8)
            box.columnconfigure(1, weight=1)
            self.channel_boxes.append(box)
            fields = {"channel": tk.StringVar(value=str(index))}
            self._entry(box, "MCS2 通道号（从 0 开始）", fields["channel"], 0)
            for row, (key, label, default) in enumerate(self.BASIC_MOTION_FIELDS, 1):
                fields[key] = tk.StringVar(value=default)
                self._entry(box, label, fields[key], row)
            ttk.Label(box, text="说明：到达判定允许相差 0.5 μm，表示目标 100 μm 时，反馈必须在 99.5～100.5 μm 内；它是停止检查条件，不是设备精度。",
                      wraplength=370, foreground="#475467").grid(row=len(self.BASIC_MOTION_FIELDS) + 1,
                                                                 column=0, columnspan=2, sticky="w", pady=(6, 0))
            self.channel_fields.append(fields)
        ttk.Label(body, text="双通道每组开始前互相等待，两侧可设置不同速度和位移；任一通道故障将停止两侧。\n"
                  "循环前后位置都相对本次固定起点，可直接观察每组是否真正回到同一个位置。",
                  wraplength=690).grid(row=2, column=0, sticky="w", pady=(0,8))
        self._toggle_advanced()

    def _toggle_advanced(self):
        # 高级区只影响数据保存方式，不改变固定起点和持续保持等安全逻辑。
        if self.show_advanced.get():
            self.advanced_common.grid(row=5, column=0, columnspan=3, sticky="ew", pady=(6, 0))
        else:
            self.advanced_common.grid_remove()
        self.settings._body_size()

    def _layout_footer(self, event):
        # 窄屏时把四个按钮排成两行，避免笔记本全屏时右侧按钮被挤出窗口。
        buttons = (self.start_button, self.stop_button, self.emergency_button, self.folder_button)
        for button in buttons:
            button.grid_forget()
        if event.width < 720:
            self.start_button.grid(row=1, column=0, sticky="ew", padx=(0, 3))
            self.stop_button.grid(row=1, column=1, sticky="ew", padx=(3, 0))
            self.emergency_button.grid(row=2, column=0, sticky="ew", padx=(0, 3), pady=(5, 0))
            self.folder_button.grid(row=2, column=1, sticky="ew", padx=(3, 0), pady=(5, 0))
        else:
            self.start_button.grid(row=1, column=0, sticky="w")
            self.stop_button.grid(row=1, column=1, padx=6)
            self.emergency_button.grid(row=1, column=2, padx=(0, 6))
            self.folder_button.grid(row=1, column=3)

    def _mode_changed(self, _event=None):
        dual = self.mode.get() == "双通道"
        for widget in self.monitors + self.channel_boxes:
            widget.grid_forget()
        self.monitors[0].grid(row=0, column=0, columnspan=1 if dual else 2, sticky="nsew", padx=(0, 4 if dual else 0))
        self.channel_boxes[0].grid(row=0, column=0, columnspan=1 if dual else 2, sticky="nsew", padx=(0,4 if dual else 0))
        if dual:
            self.monitors[1].grid(row=0, column=1, sticky="nsew", padx=(4,0))
            self.channel_boxes[1].grid(row=0, column=1, sticky="nsew", padx=(4,0))
        # Both channels always stay side-by-side. Very narrow windows scroll horizontally.
        scale = float(self.tk.call("tk", "scaling")) / (96 / 72)
        self.monitor.minimum_width = int((840 if dual else 490) * max(1, scale))
        self.settings.minimum_width = int((860 if dual else 600) * max(1, scale))
        for area in (self.monitor, self.settings):
            area.canvas.itemconfigure(area.window, width=max(area.canvas.winfo_width(), area.minimum_width))

    def _wheel(self, event):
        if isinstance(event.widget, (tk.Text, ttk.Treeview)):
            return
        for area in (self.monitor, self.settings):
            if area.contains(event.widget):
                direction = -1 if event.delta > 0 else 1
                steps = max(1, abs(int(event.delta / 120)))
                if event.state & 0x0001:
                    area.canvas.xview_scroll(direction * steps, "units")
                elif area.canvas.yview() != (0.0, 1.0):
                    area.canvas.yview_scroll(direction * steps, "units")
                return "break"

    def _read_configs(self):
        try:
            cycles = int(self.total.get().strip())
            every = int(self.save_every.get().strip())
            sample_interval = float(self.sample_interval.get().strip())
        except ValueError as exc:
            raise ValueError("循环总组数、每隔几组生成图表需填写整数；位置记录间隔需填写数字。") from exc
        configs = []
        for fields in self.channel_fields[:2 if self.mode.get() == "双通道" else 1]:
            values = {}
            for key, label, _ in self.BASIC_MOTION_FIELDS:
                try:
                    values[key] = float(fields[key].get().strip())
                except ValueError as exc:
                    raise ValueError(f"{label} 必须填写数字。") from exc
            try:
                channel = int(fields["channel"].get().strip())
            except ValueError as exc:
                raise ValueError("通道号必须填写整数。") from exc
            # 用户只填一个移动速度；回到起点时自动使用相同速度。
            values["return_velocity_um_s"] = values["move_velocity_um_s"]
            # 下面这些参数使用经过测试的自动值，避免用户必须理解并填写大量专业参数。
            values.update(acceleration_um_s2=500.0, settle_s=0.20,
                          hold_error_um=values["final_error_um"], max_move_time_s=0.0,
                          stuck_timeout_s=5.0, min_progress_um=0.02, continuous_hold=True)
            configs.append(MotionConfig(**values, channel=channel, locator=self.locator.get().strip(),
                simulate=self.simulate.get(), cycles=cycles, sample_interval_s=sample_interval,
                output_dir=self.output_dir.get().strip() or str(base_directory() / "MCS2_cycle_runs"),
                save_mode=self.SAVE_MODES[self.save_mode.get()], save_every_cycles=every))
        validate_configs(configs)
        return configs

    def _set_running(self, running):
        for widget in self.inputs:
            if isinstance(widget, ttk.Combobox):
                widget.configure(state="disabled" if running else "readonly")
            else:
                widget.configure(state="disabled" if running else "normal")
        self.start_button.configure(state="disabled" if running or self.scanning else "normal")
        self.scan_button.configure(state="disabled" if running or self.scanning else "normal")
        self.stop_button.configure(state="normal" if running else "disabled")
        self.emergency_button.configure(state="normal" if running else "disabled")

    def _start(self):
        if (self.session and self.session.is_alive()) or self.scanning:
            return
        try:
            configs = self._read_configs()
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc), parent=self)
            self.tabs.select(self.settings)
            return
        self.active_panels = {}
        for config, panel in zip(configs, self.monitors):
            panel.reset(config.channel)
            self.active_panels[config.channel] = panel
        self.session = CycleSession(configs, self.events)
        self.status.set("正在准备运行和数据目录…")
        self.status_label.configure(foreground="#182230")
        self._set_running(True)
        self.tabs.select(self.monitor)
        self.session.start()

    def _stop(self, emergency=False):
        if self.session and self.session.is_alive():
            self.status.set("正在紧急硬停止所有通道并保存数据…" if emergency else "正在减速停止所有通道并保存数据…")
            self.session.request_stop(emergency=emergency)

    def _scan(self):
        if self.simulate.get():
            messagebox.showinfo("演示模式", "演示模式不会连接位移台，也无需扫描设备。", parent=self)
            return
        self.scanning = True
        self._set_running(False)
        def scan():
            try:
                self.events.put({"type": "scan", "devices": SmarActBackend.find_devices()})
            except Exception as exc:
                self.events.put({"type": "scan", "error": str(exc)})
        threading.Thread(target=scan, daemon=True).start()

    def _choose_folder(self):
        path = filedialog.askdirectory(parent=self, initialdir=self.output_dir.get())
        if path:
            self.output_dir.set(path)

    def _open_folder(self):
        path = Path(self.last_run_dir or self.output_dir.get()).resolve()
        if path.exists():
            os.startfile(str(path))
        else:
            messagebox.showinfo("数据目录", "开始运行后会自动创建数据目录。", parent=self)

    def _append_log(self, text):
        self.log_text.configure(state="normal")
        self.log_text.insert("end", text + "\n")
        lines = int(self.log_text.index("end-1c").split(".")[0])
        if lines > 2000:
            self.log_text.delete("1.0", f"{lines - 1800}.0")
        self.log_text.see("end")
        self.log_text.configure(state="disabled")

    def _poll(self):
        start = time.monotonic()
        while time.monotonic() - start < .035:
            try:
                item = self.events.get_nowait()
            except queue.Empty:
                break
            kind = item["type"]
            panel = self.active_panels.get(item.get("channel"))
            if kind == "log":
                self._append_log(item["message"])
            elif kind == "sample" and panel:
                sample = item["sample"]
                position = item["run_position_um"]
                panel.samples.append(sample)
                panel.values["position"].set(f"{position:.6f}")
                if sample.target_um is None:
                    panel.values["target"].set("—")
                    panel.values["error"].set("—")
                else:
                    panel.values["target"].set(f"{sample.target_um:.6f}")
                    panel.values["error"].set(f"{position - sample.target_um:+.6f}")
                panel.dirty = True
            elif kind == "status" and panel:
                panel.values["speed"].set(panel.number(item["velocity_um_s"]))
                panel.values["phase"].set(item["phase"])
            elif kind == "group" and panel:
                panel.group_event(item["event"], item["row"])
                if item["event"] == "开始":
                    self.status.set(f"运行中 · 第 {item['row']['group']}/{item['row']['planned_groups']} 组 · 数据持续保存")
            elif kind == "channel_done" and panel:
                panel.values["phase"].set(item["status"] + ("：" + item["reason"] if item["reason"] else ""))
            elif kind == "alert":
                self.status.set(item["status"] + "：" + item["message"] + "；正在停止并保存…")
                self.status_label.configure(foreground="#b42318")
                self._append_log(f"[{now_iso()}] {item['status']}：{item['message']}")
            elif kind == "session_started":
                self.last_run_dir = item["run_dir"]
                self._append_log("本次数据目录：" + self.last_run_dir)
            elif kind == "session_done":
                self._set_running(False)
                self.status.set(f"{item['status']} · {item['message']}")
                self.status_label.configure(foreground="#16703c" if item["status"] == "完成" else "#b42318")
                if self.dialogs and not self.closing:
                    fn = messagebox.showinfo if item["status"] == "完成" else messagebox.showwarning
                    fn(item["status"], f"{item['message']}\n\n数据目录：{item['run_dir']}", parent=self)
            elif kind == "scan":
                self.scanning = False
                self._set_running(False)
                if item.get("error"):
                    messagebox.showerror("扫描失败", item["error"], parent=self)
                elif item["devices"]:
                    self.locator.set(item["devices"][0])
                    messagebox.showinfo("设备", "\n".join(item["devices"]), parent=self)
                else:
                    messagebox.showwarning("设备", "未扫描到设备。", parent=self)
        for panel in self.active_panels.values():
            if panel.dirty:
                panel.plot.set_samples(list(panel.samples))
                panel.dirty = False
        self.poll_id = self.after(100, self._poll)

    def _close(self):
        self.closing = True
        if self.session and self.session.is_alive():
            self.status.set("正在停止全部通道、保存数据并关闭…")
            self.session.request_stop("用户关闭窗口")
            self.after(100, self._finish_close)
        else:
            self.destroy()

    def _finish_close(self):
        if self.session and self.session.is_alive():
            self.after(100, self._finish_close)
        else:
            self.destroy()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--simulation-test":
        from test_cycle_multichannel import run_suite
        raise SystemExit(run_suite(Path(sys.argv[2]) if len(sys.argv) > 2 else base_directory() / "simulation_verification"))
    configure_dpi()
    app = CycleApp()
    if "--ui-demo" in sys.argv:
        # Explicit, hardware-free preview for verifying the packaged GUI.
        app.simulate.set(True)
        app.mode.set("双通道")
        app._mode_changed()
        app.total.set("3")
        app.dialogs = False
        app.output_dir.set(str(base_directory() / "simulation_preview"))
        for fields in app.channel_fields:
            for key, value in {"x_um": "1", "dwell_s": "0.1", "positive_negative_delay_s": "0.1",
                               "cycle_delay_s": "0.1", "move_velocity_um_s": "2"}.items():
                fields[key].set(value)
        if "--compact" in sys.argv:
            app.geometry("1024x620")
        app.after(300, app._start)
    app.mainloop()


if __name__ == "__main__":
    main()
