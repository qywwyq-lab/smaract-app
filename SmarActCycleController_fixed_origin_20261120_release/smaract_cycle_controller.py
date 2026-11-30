#!/usr/bin/env python3
"""
SmarAct MCS2 bidirectional cycle controller.

The controller runs this sequence for N cycles:
  zero current position -> move to +x -> dwell -> move to 0 -> zero ->
  wait -> move to -x -> dwell -> move to 0 -> zero -> wait before next cycle.

Position units in the GUI are micrometers. The MCS2 SDK uses picometers for
linear stages, so all real-device commands are converted internally.
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import sys
import threading
import time
import traceback
from dataclasses import asdict, dataclass
from datetime import datetime
from html import escape
from pathlib import Path
from typing import Callable, Iterable, Optional

import tkinter as tk
from tkinter import filedialog, messagebox, ttk


PM_PER_UM = 1_000_000


def um_to_pm(value_um: float) -> int:
    return int(round(value_um * PM_PER_UM))


def pm_to_um(value_pm: int) -> float:
    return float(value_pm) / PM_PER_UM


def now_iso() -> str:
    return datetime.now().isoformat(timespec="milliseconds")


_DLL_DIR_HANDLES = []


def add_smaract_dll_search_paths() -> None:
    """Make side-by-side SmarAct DLL deployment work in frozen Windows builds."""
    candidates: list[Path] = []
    if getattr(sys, "frozen", False):
        exe_dir = Path(sys.executable).resolve().parent
        meipass = Path(getattr(sys, "_MEIPASS", exe_dir))
        candidates.extend(
            [
                exe_dir,
                exe_dir / "SmarAct",
                exe_dir / "dll",
                exe_dir / "bin",
                meipass,
                meipass / "SmarAct",
            ]
        )
    candidates.extend([Path.cwd(), Path.cwd() / "SmarAct", Path.cwd() / "dll", Path.cwd() / "bin"])

    for env_name in ("SMARACT_CTL_PATH", "SMARACT_MCS2_PATH"):
        env_value = os.environ.get(env_name)
        if env_value:
            candidates.append(Path(env_value))

    seen = set()
    for candidate in candidates:
        try:
            resolved = candidate.expanduser().resolve()
        except Exception:
            continue
        if resolved in seen or not resolved.exists():
            continue
        seen.add(resolved)
        os.environ["PATH"] = str(resolved) + os.pathsep + os.environ.get("PATH", "")
        if hasattr(os, "add_dll_directory"):
            try:
                _DLL_DIR_HANDLES.append(os.add_dll_directory(str(resolved)))
            except OSError:
                pass


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


@dataclass
class MotionConfig:
    locator: str = "usb:ix:0"
    channel: int = 0
    simulate: bool = True

    x_um: float = 100.0
    move_velocity_um_s: float = 50.0
    return_velocity_um_s: float = 50.0
    acceleration_um_s2: float = 500.0
    dwell_s: float = 1.0
    positive_negative_delay_s: float = 8.0
    cycle_delay_s: float = 8.0
    cycles: int = 10

    sample_interval_s: float = 0.05
    settle_s: float = 0.20
    max_abs_position_um: float = 250.0
    max_actual_velocity_um_s: float = 200.0
    final_error_um: float = 0.50
    hold_error_um: float = 1.00
    max_move_time_s: float = 0.0
    stuck_timeout_s: float = 5.0
    min_progress_um: float = 0.02
    continuous_hold: bool = True

    output_dir: str = str(Path.cwd() / "MCS2_cycle_runs")
    save_mode: str = "sample"
    save_every_cycles: int = 5


@dataclass
class PositionSample:
    timestamp: str
    elapsed_s: float
    cycle: int
    phase: str
    target_um: Optional[float]
    position_um: float
    velocity_um_s: float
    state: int
    state_text: str
    note: str = ""


class UserAbort(Exception):
    pass


class EmergencyStop(Exception):
    pass


class StageBackend:
    """Interface used by the runner. Real and simulated backends share it."""

    def open(self) -> str:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError

    def zero(self) -> None:
        raise NotImplementedError

    def move_abs(self, target_um: float, velocity_um_s: float, acceleration_um_s2: float) -> None:
        raise NotImplementedError

    def stop(self) -> None:
        raise NotImplementedError

    def emergency_stop(self) -> None:
        # 即使第一条命令报错，也要继续尝试第二条，不能在紧急情况下半途放弃。
        errors = []
        try:
            self.stop()
        except Exception as exc:
            errors.append(f"第一次 Stop 失败：{exc}")
        time.sleep(0.05)
        try:
            self.stop()
        except Exception as exc:
            errors.append(f"第二次 Stop 失败：{exc}")
        if errors:
            raise RuntimeError("；".join(errors))

    def get_position_um(self) -> float:
        raise NotImplementedError

    def get_state(self) -> int:
        raise NotImplementedError

    def state_text(self, state: int) -> str:
        raise NotImplementedError

    def is_moving(self, state: int) -> bool:
        raise NotImplementedError

    def is_closed_loop_active(self, state: int) -> bool:
        """返回控制器是否仍在主动纠正位置；普通模拟器和真实设备都用这个判断。"""
        del state
        return False

    def failure_reason(self, state: int) -> Optional[str]:
        raise NotImplementedError


class SimulatedBackend(StageBackend):
    ACTIVE = 0x000001
    CLOSED_LOOP = 0x000002
    IN_POSITION = 0x080000

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._position_um = 0.0
        self._target_um = 0.0
        self._velocity_um_s = 1.0
        self._moving = False
        self._last_t = time.monotonic()

    def open(self) -> str:
        with self._lock:
            self._last_t = time.monotonic()
        return "模拟位移台已连接"

    def close(self) -> None:
        pass

    def _refresh_locked(self) -> None:
        now = time.monotonic()
        dt = max(0.0, now - self._last_t)
        self._last_t = now
        if not self._moving:
            return
        delta = self._target_um - self._position_um
        max_step = abs(self._velocity_um_s) * dt
        if max_step <= 0:
            return
        if abs(delta) <= max_step:
            self._position_um = self._target_um
            self._moving = False
        else:
            self._position_um += math.copysign(max_step, delta)

    def zero(self) -> None:
        with self._lock:
            self._refresh_locked()
            self._position_um = 0.0
            self._target_um = 0.0
            self._moving = False

    def move_abs(self, target_um: float, velocity_um_s: float, acceleration_um_s2: float) -> None:
        del acceleration_um_s2
        with self._lock:
            self._refresh_locked()
            self._target_um = float(target_um)
            self._velocity_um_s = max(0.001, abs(float(velocity_um_s)))
            self._moving = not math.isclose(self._position_um, self._target_um, abs_tol=1e-6)

    def stop(self) -> None:
        with self._lock:
            self._refresh_locked()
            self._target_um = self._position_um
            self._moving = False

    def get_position_um(self) -> float:
        with self._lock:
            self._refresh_locked()
            return self._position_um

    def get_state(self) -> int:
        with self._lock:
            self._refresh_locked()
            if self._moving:
                return self.ACTIVE | self.CLOSED_LOOP
            return self.IN_POSITION

    def state_text(self, state: int) -> str:
        if state & self.ACTIVE:
            return "ACTIVELY_MOVING,CLOSED_LOOP_ACTIVE"
        return "IN_POSITION"

    def is_moving(self, state: int) -> bool:
        return bool(state & self.ACTIVE)

    def is_closed_loop_active(self, state: int) -> bool:
        return bool(state & self.CLOSED_LOOP)

    def failure_reason(self, state: int) -> Optional[str]:
        del state
        return None


class SmarActBackend(StageBackend):
    FAILURE_FLAG_NAMES = (
        "END_STOP_REACHED",
        "RANGE_LIMIT_REACHED",
        "FOLLOWING_LIMIT_REACHED",
        "MOVEMENT_FAILED",
        "POSITIONER_OVERLOAD",
        "OVER_TEMPERATURE",
        "POSITIONER_FAULT",
    )

    STATE_FLAG_NAMES = (
        "ACTIVELY_MOVING",
        "CLOSED_LOOP_ACTIVE",
        "CALIBRATING",
        "REFERENCING",
        "MOVE_DELAYED",
        "SENSOR_PRESENT",
        "IS_CALIBRATED",
        "IS_REFERENCED",
        "END_STOP_REACHED",
        "RANGE_LIMIT_REACHED",
        "FOLLOWING_LIMIT_REACHED",
        "MOVEMENT_FAILED",
        "IS_STREAMING",
        "POSITIONER_OVERLOAD",
        "OVER_TEMPERATURE",
        "REFERENCE_MARK",
        "IS_PHASED",
        "POSITIONER_FAULT",
        "AMPLIFIER_ENABLED",
        "IN_POSITION",
        "BRAKE_ENABLED",
        "TACTILE_SENSING_TRIGGERED",
    )

    def __init__(self, locator: str, channel: int, continuous_hold: bool = True) -> None:
        add_smaract_dll_search_paths()
        try:
            import smaract.ctl as ctl
        except Exception as exc:
            raise RuntimeError(
                "无法导入 smaract.ctl。请先安装 MCS2 Windows SDK/Python SDK，"
                "或勾选“模拟模式”测试界面。"
            ) from exc

        self.ctl = ctl
        self.locator = locator.strip()
        self.channel = int(channel)
        self.continuous_hold = bool(continuous_hold)
        self.handle = None
        self.description = ""
        self.hold_mode_text = "尚未设置到位保持"
        self._assert_lib_compatibility()

    @staticmethod
    def find_devices() -> list[str]:
        add_smaract_dll_search_paths()
        try:
            import smaract.ctl as ctl
        except Exception as exc:
            raise RuntimeError("无法导入 smaract.ctl，无法扫描真实设备。") from exc
        buffer = ctl.FindDevices("")
        return [item.strip() for item in buffer.split("\n") if item.strip()]

    def _assert_lib_compatibility(self) -> None:
        vapi = self.ctl.api_version
        vlib = [int(i) for i in self.ctl.GetFullVersionString().split(".")]
        if vapi[0] != vlib[0]:
            raise RuntimeError(
                f"SmarActCTL Python API 与动态库主版本不一致: API={vapi}, LIB={vlib}"
            )

    def open(self) -> str:
        locator = self.locator
        if not locator or locator.lower() == "auto":
            devices = self.find_devices()
            if not devices:
                raise RuntimeError("未找到 MCS2 设备。请检查 USB/网络连接、电源和驱动。")
            locator = devices[0]

        self.handle = self.ctl.Open(locator)
        self._preflight_channel()
        # 如果上次程序异常退出后控制器还在保持位置，先把旧保持安全地关掉，再建立新零点。
        self._clear_previous_hold_before_origin()
        self._configure_channel(self.continuous_hold)
        self.locator = locator

        try:
            serial = self.ctl.GetProperty_s(self.handle, 0, self.ctl.Property.DEVICE_SERIAL_NUMBER)
            name = self.ctl.GetProperty_s(self.handle, 0, self.ctl.Property.DEVICE_NAME)
            self.description = f"{name} / {serial} / {locator}"
        except Exception:
            self.description = locator
        return self.description

    def _preflight_channel(self) -> None:
        ctl = self.ctl
        ch = self.channel
        channel_count = ctl.GetProperty_i32(self.handle, 0, ctl.Property.NUMBER_OF_CHANNELS)
        if ch < 0 or ch >= channel_count:
            raise RuntimeError(f"通道 {ch} 不存在；当前控制器通道数为 {channel_count}。")

        state = int(ctl.GetProperty_i32(self.handle, ch, ctl.Property.CHANNEL_STATE))
        if (state & int(ctl.ChannelState.SENSOR_PRESENT)) == 0:
            raise RuntimeError(
                f"通道 {ch} 未检测到位置传感器，无法执行闭环位移记录和反馈保护。"
                "请检查位置器/传感器连接、通道选择和 MCS2 配置。"
            )

        try:
            ctl.GetProperty_i64(self.handle, ch, ctl.Property.POSITION)
        except Exception as exc:
            raise RuntimeError(f"通道 {ch} 的 POSITION 属性不可读，无法进行闭环控制: {exc}") from exc

    def close(self) -> None:
        if self.handle is not None:
            self.ctl.Close(self.handle)
            self.handle = None

    def _configure_channel(self, continuous_hold: bool = True) -> None:
        # ctl 是厂家提供的控制器操作工具，ch 是这次要使用的通道号。
        ctl = self.ctl
        ch = self.channel
        # 每一次 Move 命令都按“带位置反馈的绝对位置移动”执行。
        ctl.SetProperty_i32(self.handle, ch, ctl.Property.MOVE_MODE, ctl.MoveMode.CL_ABSOLUTE)
        # 有些驱动需要先打开功率输出；不支持这个设置的驱动会跳过。
        try:
            ctl.SetProperty_i32(self.handle, ch, ctl.Property.AMPLIFIER_ENABLED, ctl.TRUE)
        except Exception:
            pass

        # 驱动类型决定是否支持厂家提供的“到位后主动保持”设置。
        try:
            channel_type = ctl.GetProperty_i32(self.handle, ch, ctl.Property.CHANNEL_TYPE)
        except Exception as exc:
            raise RuntimeError(f"通道 {ch} 无法读取驱动类型，不能确认到位保持设置：{exc}") from exc

        # 粘滑式压电驱动沿用厂家示例建议的最高闭环驱动频率。
        if channel_type == ctl.ChannelModuleType.STICK_SLIP_PIEZO_DRIVER:
            ctl.SetProperty_i32(self.handle, ch, ctl.Property.MAX_CL_FREQUENCY, 6000)

        piezo_types = (
            ctl.ChannelModuleType.STICK_SLIP_PIEZO_DRIVER,
            ctl.ChannelModuleType.PIEZO_SCANNER_DRIVER,
        )
        if channel_type in piezo_types:
            # HOLD_TIME 不是端点停留时间；它决定到位后控制器是否继续纠正位置。
            hold_value = ctl.HOLD_TIME_INFINITE if continuous_hold else 0
            try:
                ctl.SetProperty_i32(self.handle, ch, ctl.Property.HOLD_TIME, hold_value)
                confirmed = ctl.GetProperty_i32(self.handle, ch, ctl.Property.HOLD_TIME)
            except Exception as exc:
                raise RuntimeError(f"通道 {ch} 无法设置到位后主动保持：{exc}") from exc
            if int(confirmed) != int(hold_value):
                raise RuntimeError(
                    f"通道 {ch} 的到位保持设置没有生效：写入 {hold_value}，读回 {confirmed}。"
                )
            self.hold_mode_text = (
                "到位后主动保持已开启（控制器会持续根据位置反馈纠正）"
                if continuous_hold else "到位后主动保持已关闭"
            )
        else:
            # 其他驱动不使用这个压电保持时间，由驱动本身的闭环方式负责位置控制。
            self.hold_mode_text = "该驱动不使用压电保持时间，按驱动自身闭环方式工作"

    def _clear_previous_hold_before_origin(self) -> bool:
        # 先读取当前状态，避免在设备仍运动、寻零或校准时改写当前位置坐标。
        state = self.get_state()
        busy_names = ("ACTIVELY_MOVING", "REFERENCING", "CALIBRATING")
        busy_bits = sum(int(getattr(self.ctl.ChannelState, name, 0)) for name in busy_names)
        if state & busy_bits:
            raise RuntimeError(
                f"通道 {self.channel} 正在运动、寻零或校准，请先停止其他控制软件。"
            )
        # CLOSED_LOOP_ACTIVE 表示旧任务可能仍在主动保持位置；不能直接把它写成新零点。
        if not self.is_closed_loop_active(state):
            return False
        self.stop()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            time.sleep(0.05)
            state = self.get_state()
            if not self.is_moving(state) and not self.is_closed_loop_active(state):
                return True
        raise RuntimeError(
            f"通道 {self.channel} 上一次运行留下的位置保持无法关闭，已拒绝建立新起点。"
        )

    def zero(self) -> None:
        self.ctl.SetProperty_i64(self.handle, self.channel, self.ctl.Property.POSITION, 0)

    def move_abs(self, target_um: float, velocity_um_s: float, acceleration_um_s2: float) -> None:
        ctl = self.ctl
        ch = self.channel
        ctl.SetProperty_i32(self.handle, ch, ctl.Property.MOVE_MODE, ctl.MoveMode.CL_ABSOLUTE)
        ctl.SetProperty_i64(self.handle, ch, ctl.Property.MOVE_VELOCITY, um_to_pm(abs(velocity_um_s)))
        if acceleration_um_s2 > 0:
            ctl.SetProperty_i64(self.handle, ch, ctl.Property.MOVE_ACCELERATION, um_to_pm(abs(acceleration_um_s2)))
        ctl.Move(self.handle, ch, um_to_pm(target_um), 0)

    def stop(self) -> None:
        self.ctl.Stop(self.handle, self.channel, 0)

    def get_position_um(self) -> float:
        pos_pm = self.ctl.GetProperty_i64(self.handle, self.channel, self.ctl.Property.POSITION)
        return pm_to_um(pos_pm)

    def get_state(self) -> int:
        return int(self.ctl.GetProperty_i32(self.handle, self.channel, self.ctl.Property.CHANNEL_STATE))

    def state_text(self, state: int) -> str:
        names = []
        for name in self.STATE_FLAG_NAMES:
            bit = int(getattr(self.ctl.ChannelState, name, 0))
            if bit and (state & bit):
                names.append(name)
        return ",".join(names) if names else "0"

    def is_moving(self, state: int) -> bool:
        return bool(state & int(self.ctl.ChannelState.ACTIVELY_MOVING))

    def is_closed_loop_active(self, state: int) -> bool:
        bit = int(getattr(self.ctl.ChannelState, "CLOSED_LOOP_ACTIVE", 0))
        return bool(bit and (state & bit))

    def failure_reason(self, state: int) -> Optional[str]:
        flags = []
        for name in self.FAILURE_FLAG_NAMES:
            bit = int(getattr(self.ctl.ChannelState, name, 0))
            if bit and (state & bit):
                flags.append(name)

        if not flags:
            return None

        detail = ""
        try:
            error = int(self.ctl.GetProperty_i32(self.handle, self.channel, self.ctl.Property.CHANNEL_ERROR))
            detail = f"; CHANNEL_ERROR=0x{error:04X} {self.ctl.GetResultInfo(error)}"
        except Exception:
            pass
        return "控制器保护标志: " + ",".join(flags) + detail


class MotionRunner(threading.Thread):
    def __init__(self, config: MotionConfig, ui_queue: queue.Queue) -> None:
        super().__init__(daemon=True)
        self.config = config
        self.ui_queue = ui_queue
        self.stop_requested = threading.Event()
        self.emergency_requested = threading.Event()
        self.backend_lock = threading.Lock()
        self.backend: Optional[StageBackend] = None

        self.run_dir: Optional[Path] = None
        self.log_path: Optional[Path] = None
        self.samples: list[PositionSample] = []
        self.cycle_samples: list[PositionSample] = []
        self.start_monotonic = 0.0
        self.prev_sample_t: Optional[float] = None
        self.prev_sample_pos: Optional[float] = None
        self.prev_velocity_um_s = 0.0
        self.last_velocity_dt_s = 0.0
        self.current_cycle = 0
        self.emergency_reason: Optional[str] = None
        self.origin_source_position_um: Optional[float] = None

    def request_stop(self) -> None:
        self.stop_requested.set()
        with self.backend_lock:
            if self.backend is not None:
                try:
                    self.backend.stop()
                except Exception as exc:
                    self._log(f"停止命令发送失败: {exc}")

    def request_emergency(self, reason: str = "用户点击紧急停止") -> None:
        self.emergency_reason = reason
        self.emergency_requested.set()
        with self.backend_lock:
            if self.backend is not None:
                try:
                    self.backend.emergency_stop()
                except Exception as exc:
                    self._log(f"紧急停止命令发送失败: {exc}")

    def run(self) -> None:
        self.start_monotonic = time.monotonic()
        abnormal = False
        # 最终结果先保存在这里，等停止位置保持并关闭设备以后，才向界面报告完成。
        final_status = "异常停止"
        final_message = "运行尚未完成。"
        backend_opened = False
        try:
            self._prepare_output_dir()
            self._log("启动循环控制。")
            self._log("配置: " + json.dumps(asdict(self.config), ensure_ascii=False))

            backend: StageBackend
            if self.config.simulate:
                backend = SimulatedBackend()
            else:
                backend = SmarActBackend(
                    self.config.locator,
                    self.config.channel,
                    self.config.continuous_hold,
                )
            with self.backend_lock:
                self.backend = backend

            description = backend.open()
            backend_opened = True
            self._log(f"设备连接: {description}")
            self._log(f"到位保持: {getattr(backend, 'hold_mode_text', '模拟模式持续保持目标')}")

            # 整次任务只在这里建立一次固定起点，后面的每一组都使用同一个零点。
            self._establish_fixed_origin()

            for cycle in range(1, self.config.cycles + 1):
                self.current_cycle = cycle
                self.cycle_samples = []
                self._post_status(cycle, "循环开始", None, None, None)
                self._run_one_cycle(cycle)
                self._save_cycle_if_needed(cycle, abnormal=False, suffix="")
                self._log(f"循环 {cycle}/{self.config.cycles} 完成。")
                if cycle < self.config.cycles:
                    self._wait_interruptible(
                        self.config.cycle_delay_s,
                        cycle,
                        "循环间隔",
                        target_um=0.0,
                    )

            self._save_run_files()
            final_status, final_message = "完成", "所有循环已完成。"
        except UserAbort as exc:
            self._log(f"用户停止: {exc}")
            self._safe_stop()
            self._save_cycle_if_needed(self.current_cycle, abnormal=True, suffix="_user_stop")
            self._save_run_files()
            final_status, final_message = "已停止", str(exc)
        except EmergencyStop as exc:
            abnormal = True
            reason = str(exc)
            self.emergency_reason = reason
            self._log(f"紧急停止: {reason}")
            self._safe_emergency_stop()
            self._save_cycle_if_needed(self.current_cycle, abnormal=True, suffix="_emergency")
            self._save_run_files()
            self._write_incident_file(reason)
            final_status, final_message = "紧急停止", reason
        except Exception as exc:
            abnormal = True
            reason = f"{exc}"
            self.emergency_reason = reason
            self._log("异常: " + reason)
            self._log(traceback.format_exc())
            self._safe_emergency_stop()
            self._save_cycle_if_needed(self.current_cycle, abnormal=True, suffix="_exception")
            self._save_run_files()
            self._write_incident_file(reason)
            final_status, final_message = "异常停止", reason
        finally:
            with self.backend_lock:
                backend = self.backend
                self.backend = None
            if backend is not None:
                # 持续保持只在任务运行期间开启；界面显示“完成”前必须确认它已经关闭。
                if backend_opened:
                    try:
                        self._release_position_hold(backend)
                    except Exception as exc:
                        release_message = f"结束位置保持失败：{exc}"
                        self._log(release_message)
                        final_status = "异常停止"
                        final_message = release_message + "；请检查控制器状态，必要时断开设备电源。"
                try:
                    backend.close()
                except Exception as exc:
                    self._log(f"关闭设备失败: {exc}")
                    final_status = "异常停止"
                    final_message = f"关闭设备失败：{exc}"
            self._post_done(final_status, final_message)

    def _release_position_hold(self, backend: StageBackend) -> None:
        # 第一次 Stop 用于正常减速并取消到位保持；设备已经静止时不会造成新的移动。
        backend.stop()
        deadline = time.monotonic() + 2.0
        second_stop_sent = False
        while True:
            state = backend.get_state()
            moving = backend.is_moving(state)
            holding = backend.is_closed_loop_active(state)
            if not moving and not holding:
                return
            # 如果减速已经结束但保持仍未退出，再发一次 Stop，只用于退出剩余的保持状态。
            if not moving and holding and not second_stop_sent:
                backend.stop()
                second_stop_sent = True
            if time.monotonic() >= deadline:
                raise RuntimeError("发送停止命令后，控制器仍报告正在运动或主动保持位置")
            time.sleep(0.05)

    def _run_one_cycle(self, cycle: int) -> None:
        # x 是从固定起点向任意一侧移动的距离。
        x = abs(self.config.x_um)
        # 先去正端点，停留后回到整次任务唯一的固定起点。
        self._move_to(cycle, x, self.config.move_velocity_um_s, "正向到 +x")
        self._hold(cycle, x, self.config.dwell_s, "正向停留")
        self._move_to(cycle, 0.0, self.config.return_velocity_um_s, "正向返回固定起点")
        self._record_return_position(cycle, "正向")
        self._wait_interruptible(self.config.positive_negative_delay_s, cycle, "正反向间隔", target_um=0.0)

        # 再去负端点，停留后仍回到同一个固定起点；这里不再重新设零。
        self._move_to(cycle, -x, self.config.move_velocity_um_s, "反向到 -x")
        self._hold(cycle, -x, self.config.dwell_s, "反向停留")
        self._move_to(cycle, 0.0, self.config.return_velocity_um_s, "反向返回固定起点")
        self._record_return_position(cycle, "反向")

    def _establish_fixed_origin(self) -> None:
        # 读取原来的控制器坐标，只用于日志；这个数不是第二个传感器的读数。
        self._check_abort()
        before_um = self._backend().get_position_um()
        self.origin_source_position_um = before_um
        self._log(f"建立本次固定起点：设零前控制器坐标 {before_um:.6f} μm")

        # 只在整次任务开始时把当前位置命名为 0；这里不让位移台发生移动。
        self._backend().zero()
        self.prev_sample_t = None
        self.prev_sample_pos = None
        self.prev_velocity_um_s = 0.0
        time.sleep(min(0.10, max(0.0, self.config.settle_s)))
        sample = self._sample(0, "固定起点已建立", target_um=0.0, note="整次任务只设零这一次")
        self._common_safety(sample, target_um=0.0)
        if self.config.final_error_um > 0 and abs(sample.position_um) > self.config.final_error_um:
            raise EmergencyStop(
                f"固定起点设置失败：设零后读数为 {sample.position_um:.6g} μm，超过允许偏差 "
                f"{self.config.final_error_um:.6g} μm"
            )
        self._log("固定起点建立完成；后续所有组都回到这个起点，不再重新设零。")

    def _record_return_position(self, cycle: int, direction: str) -> None:
        # 普通单通道版本不需要额外汇总；多通道记录版本会改写这个函数保存数据。
        del cycle, direction

    def _move_to(self, cycle: int, target_um: float, velocity_um_s: float, phase: str) -> None:
        self._check_abort()
        if velocity_um_s <= 0:
            raise ValueError(f"{phase}: 速度必须大于 0")
        # 在发送命令前先检查目标，防止错误参数让位移台越过固定起点两侧的安全范围。
        if self.config.max_abs_position_um > 0 and abs(target_um) > self.config.max_abs_position_um:
            raise EmergencyStop(
                f"{phase}: 目标 {target_um:.6g} μm 超过离固定起点最远允许距离 "
                f"±{self.config.max_abs_position_um:.6g} μm"
            )

        start_pos = self._backend().get_position_um()
        distance_um = abs(target_um - start_pos)
        self._log(
            f"循环 {cycle}: {phase}, target={target_um:.6g} um, "
            f"v={velocity_um_s:.6g} um/s, start={start_pos:.6g} um"
        )
        self._backend().move_abs(target_um, velocity_um_s, self.config.acceleration_um_s2)

        start_t = time.monotonic()
        timeout_s = self._move_timeout(distance_um, velocity_um_s)
        last_progress_t = start_t
        last_progress_pos = start_pos
        movement_seen = False

        while True:
            self._sleep_sample()
            sample = self._sample(cycle, phase, target_um=target_um)
            self._common_safety(sample, target_um=target_um)

            state = sample.state
            moving = self._backend().is_moving(state)
            movement_seen = movement_seen or moving
            elapsed = time.monotonic() - start_t

            if abs(sample.position_um - last_progress_pos) >= self.config.min_progress_um:
                last_progress_pos = sample.position_um
                last_progress_t = time.monotonic()

            if self.config.stuck_timeout_s > 0 and distance_um > max(self.config.final_error_um, self.config.min_progress_um) * 2:
                no_progress_s = time.monotonic() - last_progress_t
                if moving and elapsed > 0.5 and no_progress_s >= self.config.stuck_timeout_s:
                    raise EmergencyStop(
                        f"{phase}: 可能卡住，{no_progress_s:.2f}s 内位置变化小于 "
                        f"{self.config.min_progress_um:g} um"
                    )

            if elapsed > timeout_s:
                raise EmergencyStop(f"{phase}: 超过单段最大运动时间 {timeout_s:.2f}s")

            # 很短的移动可能在第一次读取前就完成；此时只要已经进入允许范围，也可以开始到位确认。
            within_allowed_error = (
                self.config.final_error_um <= 0
                or abs(sample.position_um - target_um) <= self.config.final_error_um
            )
            can_finish = movement_seen or elapsed >= 0.30 or within_allowed_error
            if can_finish and not moving:
                # 控制器不再报告移动后，还要连续观察一小段时间，不能只凭一次读数就判定到位。
                self._confirm_stable_arrival(cycle, target_um, phase)
                return

    def _confirm_stable_arrival(self, cycle: int, target_um: float, phase: str) -> None:
        # settle_s 默认是 0.2 秒；设成 0 时仍至少读取一次最终位置。
        end_t = time.monotonic() + max(0.0, self.config.settle_s)
        checked_once = False
        while not checked_once or time.monotonic() < end_t:
            self._sleep_sample()
            sample = self._sample(cycle, phase + " 到位确认", target_um=target_um)
            self._common_safety(sample, target_um=target_um)
            checked_once = True
            if self._backend().is_moving(sample.state):
                raise EmergencyStop(f"{phase}: 到位确认期间控制器又报告正在移动")
            final_error = abs(sample.position_um - target_um)
            if self.config.final_error_um > 0 and final_error > self.config.final_error_um:
                raise EmergencyStop(
                    f"{phase}: 当前位置与目标相差 {final_error:.6g} μm，超过允许值 "
                    f"{self.config.final_error_um:.6g} μm"
                )

    def _hold(self, cycle: int, target_um: float, duration_s: float, phase: str) -> None:
        self._check_abort()
        if duration_s <= 0:
            return
        self._log(f"循环 {cycle}: {phase} {duration_s:.3g}s")
        end_t = time.monotonic() + duration_s
        while time.monotonic() < end_t:
            self._sleep_sample()
            sample = self._sample(cycle, phase, target_um=target_um)
            self._common_safety(sample, target_um=target_um)
            self._check_stationary_error(sample, target_um)

    def _wait_interruptible(self, duration_s: float, cycle: int, phase: str, target_um: Optional[float]) -> None:
        if duration_s <= 0:
            return
        self._log(f"循环 {cycle}: {phase} {duration_s:.3g}s")
        end_t = time.monotonic() + duration_s
        while time.monotonic() < end_t:
            self._sleep_sample()
            sample = self._sample(cycle, phase, target_um=target_um)
            self._common_safety(sample, target_um=target_um)
            self._check_stationary_error(sample, target_um)

    def _check_stationary_error(self, sample: PositionSample, target_um: Optional[float]) -> None:
        # 只有等待或停留时才调用这里；移动途中离目标很远属于正常现象。
        if target_um is None or self.config.hold_error_um <= 0:
            return
        error = abs(sample.position_um - target_um)
        if error > self.config.hold_error_um:
            raise EmergencyStop(
                f"{sample.phase}: 当前位置离应保持的位置相差 {error:.6g} μm，超过允许值 "
                f"{self.config.hold_error_um:.6g} μm"
            )

    def _sample(self, cycle: int, phase: str, target_um: Optional[float], note: str = "") -> PositionSample:
        self._check_abort()
        backend = self._backend()
        monotonic_now = time.monotonic()
        position_um = backend.get_position_um()
        state = backend.get_state()
        state_text = backend.state_text(state)

        sample_note = note
        if self.prev_sample_t is None or self.prev_sample_pos is None:
            velocity = 0.0
        else:
            dt = max(1e-9, monotonic_now - self.prev_sample_t)
            min_velocity_dt = max(0.005, self.config.sample_interval_s * 0.5)
            if dt >= min_velocity_dt:
                velocity = (position_um - self.prev_sample_pos) / dt
                self.prev_velocity_um_s = velocity
                self.last_velocity_dt_s = dt
            else:
                velocity = self.prev_velocity_um_s
                short_dt_note = f"velocity reused; dt={dt:.6f}s < {min_velocity_dt:.6f}s"
                sample_note = f"{sample_note}; {short_dt_note}" if sample_note else short_dt_note
        self.prev_sample_t = monotonic_now
        self.prev_sample_pos = position_um

        sample = PositionSample(
            timestamp=now_iso(),
            elapsed_s=monotonic_now - self.start_monotonic,
            cycle=cycle,
            phase=phase,
            target_um=target_um,
            position_um=position_um,
            velocity_um_s=velocity,
            state=state,
            state_text=state_text,
            note=sample_note,
        )
        self.samples.append(sample)
        self.cycle_samples.append(sample)
        self.ui_queue.put({"type": "sample", "sample": sample})
        self._post_status(cycle, phase, position_um, velocity, state_text)
        return sample

    def _common_safety(self, sample: PositionSample, target_um: Optional[float]) -> None:
        failure = self._backend().failure_reason(sample.state)
        if failure:
            raise EmergencyStop(f"{sample.phase}: {failure}")

        if self.config.max_abs_position_um > 0 and abs(sample.position_um) > self.config.max_abs_position_um:
            raise EmergencyStop(
                f"{sample.phase}: 实际位置 {sample.position_um:.6g} um 超过最大位移保护 "
                f"+/-{self.config.max_abs_position_um:.6g} um"
            )

        if self.config.max_actual_velocity_um_s > 0 and abs(sample.velocity_um_s) > self.config.max_actual_velocity_um_s:
            raise EmergencyStop(
                f"{sample.phase}: 反馈速度 {sample.velocity_um_s:.6g} um/s 超过最大速度保护 "
                f"{self.config.max_actual_velocity_um_s:.6g} um/s"
            )

    def _move_timeout(self, distance_um: float, velocity_um_s: float) -> float:
        if self.config.max_move_time_s > 0:
            return self.config.max_move_time_s
        expected_s = distance_um / max(abs(velocity_um_s), 1e-9)
        return max(5.0, expected_s * 3.0 + 3.0)

    def _sleep_sample(self) -> None:
        self._check_abort()
        interval = clamp(self.config.sample_interval_s, 0.01, 5.0)
        deadline = time.monotonic() + interval
        while True:
            self._check_abort()
            remaining_s = deadline - time.monotonic()
            if remaining_s <= 0:
                return
            time.sleep(min(0.02, remaining_s))

    def _check_abort(self) -> None:
        if self.emergency_requested.is_set():
            raise EmergencyStop(self.emergency_reason or "用户请求紧急停止")
        if self.stop_requested.is_set():
            raise UserAbort("用户请求停止")

    def _backend(self) -> StageBackend:
        if self.backend is None:
            raise RuntimeError("设备后端尚未初始化")
        return self.backend

    def _safe_stop(self) -> None:
        with self.backend_lock:
            backend = self.backend
        if backend is not None:
            try:
                backend.stop()
            except Exception as exc:
                self._log(f"停止设备失败: {exc}")

    def _safe_emergency_stop(self) -> None:
        with self.backend_lock:
            backend = self.backend
        if backend is not None:
            try:
                backend.emergency_stop()
            except Exception as exc:
                self._log(f"紧急停止设备失败: {exc}")

    def _prepare_output_dir(self) -> None:
        root = Path(self.config.output_dir).expanduser()
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.run_dir = root / f"run_{timestamp}"
        (self.run_dir / "cycles").mkdir(parents=True, exist_ok=True)
        (self.run_dir / "incidents").mkdir(parents=True, exist_ok=True)
        self.log_path = self.run_dir / "run.log"

    def _log(self, message: str) -> None:
        line = f"[{now_iso()}] {message}"
        if self.log_path is not None:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            with self.log_path.open("a", encoding="utf-8") as f:
                f.write(line + "\n")
        self.ui_queue.put({"type": "log", "message": line})

    def _post_status(
        self,
        cycle: int,
        phase: str,
        position_um: Optional[float],
        velocity_um_s: Optional[float],
        state_text: Optional[str],
    ) -> None:
        self.ui_queue.put(
            {
                "type": "status",
                "cycle": cycle,
                "phase": phase,
                "position_um": position_um,
                "velocity_um_s": velocity_um_s,
                "state_text": state_text,
            }
        )

    def _post_done(self, status: str, message: str) -> None:
        self.ui_queue.put(
            {
                "type": "done",
                "status": status,
                "message": message,
                "run_dir": str(self.run_dir) if self.run_dir else "",
                "log_path": str(self.log_path) if self.log_path else "",
            }
        )

    def _save_cycle_if_needed(self, cycle: int, abnormal: bool, suffix: str) -> None:
        if not self.cycle_samples or self.run_dir is None or cycle <= 0:
            return

        mode = self.config.save_mode
        should_save = abnormal
        if mode == "all":
            should_save = True
        elif mode == "sample":
            every = max(1, self.config.save_every_cycles)
            should_save = should_save or cycle == 1 or cycle == self.config.cycles or cycle % every == 0
        elif mode == "incident":
            should_save = should_save

        if not should_save:
            return

        folder = self.run_dir / ("incidents" if abnormal else "cycles")
        name = f"cycle_{cycle:04d}{suffix}"
        write_csv(folder / f"{name}.csv", self.cycle_samples)
        write_svg_plot(folder / f"{name}.svg", self.cycle_samples, f"Cycle {cycle:04d}{suffix}")
        self._log(f"已保存循环文件: {folder / name}")

    def _save_run_files(self) -> None:
        if self.run_dir is None:
            return
        write_csv(self.run_dir / "run_positions.csv", self.samples)
        write_svg_plot(self.run_dir / "run_overview.svg", self.samples, "Run overview")
        summary = {
            "started_at": self.samples[0].timestamp if self.samples else now_iso(),
            "ended_at": now_iso(),
            "config": asdict(self.config),
            "sample_count": len(self.samples),
            "emergency_reason": self.emergency_reason,
        }
        with (self.run_dir / "summary.json").open("w", encoding="utf-8") as f:
            json.dump(summary, f, ensure_ascii=False, indent=2)

    def _write_incident_file(self, reason: str) -> None:
        if self.run_dir is None:
            return
        causes = probable_causes(reason)
        path = self.run_dir / "incidents" / "incident.log"
        with path.open("a", encoding="utf-8") as f:
            f.write(f"[{now_iso()}] {reason}\n")
            f.write("可能原因:\n")
            for item in causes:
                f.write(f"- {item}\n")
        self._log(f"突发状况记录: {path}")


def probable_causes(reason: str) -> list[str]:
    text = reason.lower()
    causes = []
    if "卡住" in reason or "progress" in text:
        causes.append("机械卡滞、负载过大、线缆拉扯、导轨阻塞或放大器未使能。")
    if "end_stop" in text or "限位" in reason:
        causes.append("触及机械/软件限位，检查目标位移、当前位置零点和行程范围。")
    if "range_limit" in text or "最大位移" in reason:
        causes.append("目标或反馈位置超出保护范围，也可能是单位设置错误。")
    if "following" in text or "到位误差" in reason or "偏离" in reason:
        causes.append("闭环跟随失败、速度/加速度过高、负载过大、未参考或控制参数不合适。")
    if "速度" in reason:
        causes.append("速度阈值过低、反馈采样噪声、编码器跳变或实际运动过快。")
    if "overload" in text or "fault" in text:
        causes.append("驱动器过载、位置器故障或电气连接异常。")
    if not causes:
        causes.append("查看 run.log 和循环 CSV，结合控制器状态位、位置曲线和设备连线排查。")
    return causes


def write_csv(path: Path, samples: Iterable[PositionSample]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(PositionSample.__dataclass_fields__.keys())
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for sample in samples:
            row = asdict(sample)
            row["elapsed_s"] = f"{sample.elapsed_s:.6f}"
            row["position_um"] = f"{sample.position_um:.9f}"
            row["velocity_um_s"] = f"{sample.velocity_um_s:.9f}"
            row["target_um"] = "" if sample.target_um is None else f"{sample.target_um:.9f}"
            writer.writerow(row)


def write_svg_plot(path: Path, samples: Iterable[PositionSample], title: str) -> None:
    data = list(samples)
    if not data:
        return

    width, height = 1100, 620
    left, right, top, bottom = 70, 30, 50, 70
    plot_w = width - left - right
    plot_h = height - top - bottom

    t0 = data[0].elapsed_s
    xs = [s.elapsed_s - t0 for s in data]
    ys = [s.position_um for s in data]
    target_ys = [s.target_um for s in data if s.target_um is not None]

    x_min, x_max = min(xs), max(xs)
    if math.isclose(x_min, x_max):
        x_max = x_min + 1.0
    y_min = min(ys + target_ys) if target_ys else min(ys)
    y_max = max(ys + target_ys) if target_ys else max(ys)
    if math.isclose(y_min, y_max):
        y_min -= 1.0
        y_max += 1.0
    margin = (y_max - y_min) * 0.10
    y_min -= margin
    y_max += margin

    def sx(x: float) -> float:
        return left + (x - x_min) / (x_max - x_min) * plot_w

    def sy(y: float) -> float:
        return top + (y_max - y) / (y_max - y_min) * plot_h

    pos_points = " ".join(f"{sx(x):.2f},{sy(y):.2f}" for x, y in zip(xs, ys))
    target_segments = []
    current_segment = []
    for x, sample in zip(xs, data):
        if sample.target_um is None:
            if len(current_segment) > 1:
                target_segments.append(current_segment)
            current_segment = []
        else:
            current_segment.append((x, sample.target_um))
    if len(current_segment) > 1:
        target_segments.append(current_segment)

    grid = []
    for i in range(6):
        gx = left + plot_w * i / 5
        gy = top + plot_h * i / 5
        xtick = x_min + (x_max - x_min) * i / 5
        ytick = y_max - (y_max - y_min) * i / 5
        grid.append(f'<line x1="{gx:.1f}" y1="{top}" x2="{gx:.1f}" y2="{top + plot_h}" stroke="#e5e7eb"/>')
        grid.append(f'<line x1="{left}" y1="{gy:.1f}" x2="{left + plot_w}" y2="{gy:.1f}" stroke="#e5e7eb"/>')
        grid.append(f'<text x="{gx:.1f}" y="{height - 35}" text-anchor="middle" font-size="12" fill="#4b5563">{xtick:.1f}</text>')
        grid.append(f'<text x="{left - 10}" y="{gy + 4:.1f}" text-anchor="end" font-size="12" fill="#4b5563">{ytick:.3g}</text>')

    target_paths = []
    for segment in target_segments:
        points = " ".join(f"{sx(x):.2f},{sy(y):.2f}" for x, y in segment)
        target_paths.append(
            f'<polyline points="{points}" fill="none" stroke="#dc2626" '
            f'stroke-width="2" stroke-dasharray="8 6"/>'
        )

    svg = f"""<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">
  <rect width="100%" height="100%" fill="#ffffff"/>
  <text x="{left}" y="30" font-size="20" font-family="Arial, sans-serif" fill="#111827">{escape(title)}</text>
  {"".join(grid)}
  <rect x="{left}" y="{top}" width="{plot_w}" height="{plot_h}" fill="none" stroke="#111827"/>
  <polyline points="{pos_points}" fill="none" stroke="#2563eb" stroke-width="2.5"/>
  {"".join(target_paths)}
  <text x="{left + plot_w / 2}" y="{height - 10}" text-anchor="middle" font-size="14" font-family="Arial, sans-serif" fill="#111827">time (s)</text>
  <text x="18" y="{top + plot_h / 2}" text-anchor="middle" font-size="14" font-family="Arial, sans-serif" fill="#111827" transform="rotate(-90 18 {top + plot_h / 2})">position (um)</text>
  <line x1="{width - 250}" y1="28" x2="{width - 210}" y2="28" stroke="#2563eb" stroke-width="2.5"/>
  <text x="{width - 200}" y="32" font-size="13" font-family="Arial, sans-serif" fill="#111827">actual position</text>
  <line x1="{width - 250}" y1="48" x2="{width - 210}" y2="48" stroke="#dc2626" stroke-width="2" stroke-dasharray="8 6"/>
  <text x="{width - 200}" y="52" font-size="13" font-family="Arial, sans-serif" fill="#111827">target</text>
</svg>
"""
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(svg, encoding="utf-8")


def run_self_test(output_path: Optional[str] = None) -> int:
    result = {
        "timestamp": now_iso(),
        "status": "ok",
        "frozen": bool(getattr(sys, "frozen", False)),
        "executable": sys.executable,
        "cwd": str(Path.cwd()),
        "tkinter": "ok",
        "smaract_ctl": {},
        "device": {},
        "errors": [],
    }

    try:
        add_smaract_dll_search_paths()
        import smaract.ctl as ctl

        def safe_read(label: str, func: Callable, *args) -> dict:
            try:
                return {"ok": True, "value": func(*args)}
            except Exception as exc:
                info = str(exc)
                code = getattr(exc, "code", None)
                if code is not None:
                    try:
                        info = f"{ctl.GetResultInfo(code)} (0x{int(code):04X})"
                    except Exception:
                        info = f"{exc} (0x{int(code):04X})"
                return {"ok": False, "error": f"{label}: {info}"}

        result["smaract_ctl"] = {
            "api_version": list(ctl.api_version),
            "library_version": ctl.GetFullVersionString(),
        }

        devices = [item.strip() for item in ctl.FindDevices("").split("\n") if item.strip()]
        result["device"]["locators"] = devices
        if devices:
            handle = None
            try:
                handle = ctl.Open(devices[0])
                result["device"]["opened_locator"] = devices[0]
                result["device"]["serial_number"] = safe_read(
                    "DEVICE_SERIAL_NUMBER", ctl.GetProperty_s, handle, 0, ctl.Property.DEVICE_SERIAL_NUMBER
                )
                result["device"]["name"] = safe_read(
                    "DEVICE_NAME", ctl.GetProperty_s, handle, 0, ctl.Property.DEVICE_NAME
                )
                channel_count_read = safe_read(
                    "NUMBER_OF_CHANNELS", ctl.GetProperty_i32, handle, 0, ctl.Property.NUMBER_OF_CHANNELS
                )
                result["device"]["number_of_channels"] = channel_count_read
                channels = []
                if channel_count_read["ok"]:
                    for ch in range(int(channel_count_read["value"])):
                        state_read = safe_read("CHANNEL_STATE", ctl.GetProperty_i32, handle, ch, ctl.Property.CHANNEL_STATE)
                        sensor_present = False
                        if state_read["ok"]:
                            sensor_present = bool(int(state_read["value"]) & int(ctl.ChannelState.SENSOR_PRESENT))
                        channel_info = {
                            "channel": ch,
                            "type": safe_read("CHANNEL_TYPE", ctl.GetProperty_i32, handle, ch, ctl.Property.CHANNEL_TYPE),
                            "state": state_read,
                            "sensor_present": sensor_present,
                            "positioner_type": safe_read(
                                "POSITIONER_TYPE", ctl.GetProperty_i32, handle, ch, ctl.Property.POSITIONER_TYPE
                            ),
                            "positioner_name": safe_read(
                                "POSITIONER_TYPE_NAME", ctl.GetProperty_s, handle, ch, ctl.Property.POSITIONER_TYPE_NAME
                            ),
                            "position_pm": safe_read("POSITION", ctl.GetProperty_i64, handle, ch, ctl.Property.POSITION),
                        }
                        channels.append(channel_info)
                    if not any(item["sensor_present"] for item in channels):
                        result["status"] = "warning"
                        result["errors"].append("所有通道均未检测到位置传感器；真实闭环循环控制会被拒绝启动。")
                result["device"]["channels"] = channels
            finally:
                if handle is not None:
                    ctl.Close(handle)
        else:
            result["status"] = "warning"
            result["errors"].append("未扫描到 MCS2 设备。")
    except Exception as exc:
        result["status"] = "error"
        result["errors"].append(str(exc))
        result["traceback"] = traceback.format_exc()

    text = json.dumps(result, ensure_ascii=False, indent=2)
    if output_path:
        Path(output_path).write_text(text, encoding="utf-8")
    else:
        print(text)
    return 0 if result["status"] in ("ok", "warning") else 1


class LivePlot(tk.Canvas):
    def __init__(self, master: tk.Misc) -> None:
        super().__init__(master, background="white", highlightthickness=1, highlightbackground="#d1d5db")
        self.samples: list[PositionSample] = []
        self.bind("<Configure>", lambda _event: self.redraw())

    def set_samples(self, samples: list[PositionSample]) -> None:
        self.samples = samples[-3000:]
        self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        w = max(200, self.winfo_width())
        h = max(160, self.winfo_height())
        left, right, top, bottom = 58, 16, 22, 42
        plot_w = w - left - right
        plot_h = h - top - bottom
        self.create_rectangle(0, 0, w, h, fill="white", outline="")
        self.create_rectangle(left, top, left + plot_w, top + plot_h, outline="#111827")

        if not self.samples:
            self.create_text(w / 2, h / 2, text="等待数据", fill="#6b7280", font=("Segoe UI", 12))
            return

        t0 = self.samples[0].elapsed_s
        xs = [s.elapsed_s - t0 for s in self.samples]
        ys = [s.position_um for s in self.samples]
        target_ys = [s.target_um for s in self.samples if s.target_um is not None]
        x_min, x_max = min(xs), max(xs)
        if math.isclose(x_min, x_max):
            x_max = x_min + 1
        y_min = min(ys + target_ys) if target_ys else min(ys)
        y_max = max(ys + target_ys) if target_ys else max(ys)
        if math.isclose(y_min, y_max):
            y_min -= 1
            y_max += 1
        margin = (y_max - y_min) * 0.10
        y_min -= margin
        y_max += margin

        def sx(x: float) -> float:
            return left + (x - x_min) / (x_max - x_min) * plot_w

        def sy(y: float) -> float:
            return top + (y_max - y) / (y_max - y_min) * plot_h

        for i in range(6):
            gx = left + plot_w * i / 5
            gy = top + plot_h * i / 5
            xtick = x_min + (x_max - x_min) * i / 5
            ytick = y_max - (y_max - y_min) * i / 5
            self.create_line(gx, top, gx, top + plot_h, fill="#e5e7eb")
            self.create_line(left, gy, left + plot_w, gy, fill="#e5e7eb")
            self.create_text(gx, h - 20, text=f"{xtick:.1f}", fill="#4b5563", font=("Segoe UI", 8))
            self.create_text(left - 8, gy, text=f"{ytick:.3g}", anchor="e", fill="#4b5563", font=("Segoe UI", 8))

        if len(self.samples) > 1:
            pos_points = []
            target_points = []
            for x, sample in zip(xs, self.samples):
                pos_points.extend((sx(x), sy(sample.position_um)))
                if sample.target_um is not None:
                    target_points.extend((sx(x), sy(sample.target_um)))
            self.create_line(*pos_points, fill="#2563eb", width=2)
            if len(target_points) >= 4:
                self.create_line(*target_points, fill="#dc2626", width=2, dash=(6, 4))

        self.create_text(left + 6, top + 6, text="position / target (um)", anchor="nw", fill="#111827", font=("Segoe UI", 9))
        self.create_text(left + plot_w - 6, top + 6, text="blue=actual, red=target", anchor="ne", fill="#4b5563", font=("Segoe UI", 9))


class App(tk.Tk):
    SAVE_LABELS = {
        "抽样保存": "sample",
        "每圈保存": "all",
        "仅异常保存": "incident",
    }
    SAVE_LABELS_REVERSE = {v: k for k, v in SAVE_LABELS.items()}

    def __init__(self) -> None:
        super().__init__()
        self.title("SmarAct MCS2 循环位移控制")
        self.geometry("1180x780")
        self.minsize(1040, 700)

        self.ui_queue: queue.Queue = queue.Queue()
        self.runner: Optional[MotionRunner] = None
        self.samples: list[PositionSample] = []
        self.vars: dict[str, tk.Variable] = {}

        self._build_ui()
        self.after(100, self._poll_queue)

    def _build_ui(self) -> None:
        self.columnconfigure(0, weight=0)
        self.columnconfigure(1, weight=1)
        self.rowconfigure(0, weight=1)

        left = ttk.Frame(self, padding=10)
        left.grid(row=0, column=0, sticky="ns")
        right = ttk.Frame(self, padding=(0, 10, 10, 10))
        right.grid(row=0, column=1, sticky="nsew")
        right.rowconfigure(0, weight=3)
        right.rowconfigure(1, weight=2)
        right.columnconfigure(0, weight=1)

        self._build_settings(left)

        self.plot = LivePlot(right)
        self.plot.grid(row=0, column=0, sticky="nsew")

        lower = ttk.Frame(right)
        lower.grid(row=1, column=0, sticky="nsew", pady=(8, 0))
        lower.rowconfigure(1, weight=1)
        lower.columnconfigure(0, weight=1)

        status_frame = ttk.Frame(lower)
        status_frame.grid(row=0, column=0, sticky="ew", pady=(0, 6))
        for i in range(4):
            status_frame.columnconfigure(i, weight=1)
        self.status_cycle = ttk.Label(status_frame, text="循环: -")
        self.status_phase = ttk.Label(status_frame, text="阶段: 待机")
        self.status_pos = ttk.Label(status_frame, text="位置: - um")
        self.status_vel = ttk.Label(status_frame, text="速度: - um/s")
        self.status_cycle.grid(row=0, column=0, sticky="w")
        self.status_phase.grid(row=0, column=1, sticky="w")
        self.status_pos.grid(row=0, column=2, sticky="w")
        self.status_vel.grid(row=0, column=3, sticky="w")

        self.log_text = tk.Text(lower, height=9, wrap="word", font=("Consolas", 9))
        self.log_text.grid(row=1, column=0, sticky="nsew")
        scroll = ttk.Scrollbar(lower, orient="vertical", command=self.log_text.yview)
        scroll.grid(row=1, column=1, sticky="ns")
        self.log_text.configure(yscrollcommand=scroll.set)

    def _build_settings(self, parent: ttk.Frame) -> None:
        parent.columnconfigure(0, weight=1)

        device = self._section(parent, "设备", 0)
        self.vars["simulate"] = tk.BooleanVar(value=True)
        ttk.Checkbutton(device, text="模拟模式", variable=self.vars["simulate"]).grid(row=0, column=0, sticky="w", columnspan=3)
        self._entry(device, "定位符", "locator", "usb:ix:0", 1, width=22)
        self._entry(device, "通道", "channel", "0", 2, width=8)
        ttk.Button(device, text="扫描设备", command=self._scan_devices).grid(row=3, column=0, sticky="ew", pady=(6, 0))
        ttk.Button(device, text="选择输出目录", command=self._choose_output_dir).grid(row=3, column=1, sticky="ew", padx=(6, 0), pady=(6, 0))

        motion = self._section(parent, "运动参数", 1)
        self._entry(motion, "目标 x (um)", "x_um", "100", 0)
        self._entry(motion, "去程速度 (um/s)", "move_velocity_um_s", "50", 1)
        self._entry(motion, "回程速度 (um/s)", "return_velocity_um_s", "50", 2)
        self._entry(motion, "加速度 (um/s^2)", "acceleration_um_s2", "500", 3)
        self._entry(motion, "停留 t (s)", "dwell_s", "1", 4)
        self._entry(motion, "正反向间隔 (s)", "positive_negative_delay_s", "8", 5)
        self._entry(motion, "循环间隔 (s)", "cycle_delay_s", "8", 6)
        self._entry(motion, "循环次数 n", "cycles", "10", 7)

        safety = self._section(parent, "保护条件", 2)
        self._entry(safety, "采样间隔 (s)", "sample_interval_s", "0.05", 0)
        self._entry(safety, "最大位移 +/-um", "max_abs_position_um", "250", 1)
        self._entry(safety, "最大反馈速度 (um/s)", "max_actual_velocity_um_s", "200", 2)
        self._entry(safety, "到位误差 (um)", "final_error_um", "0.5", 3)
        self._entry(safety, "停留误差 (um)", "hold_error_um", "1.0", 4)
        self._entry(safety, "单段超时 (s, 0自动)", "max_move_time_s", "0", 5)
        self._entry(safety, "卡住超时 (s)", "stuck_timeout_s", "5", 6)
        self._entry(safety, "最小进展 (um)", "min_progress_um", "0.02", 7)

        save = self._section(parent, "保存", 3)
        self._entry(save, "输出目录", "output_dir", str(Path.cwd() / "MCS2_cycle_runs"), 0, width=28)
        self.vars["save_mode_label"] = tk.StringVar(value="抽样保存")
        ttk.Label(save, text="保存模式").grid(row=1, column=0, sticky="w", pady=3)
        ttk.Combobox(
            save,
            textvariable=self.vars["save_mode_label"],
            values=list(self.SAVE_LABELS.keys()),
            state="readonly",
            width=14,
        ).grid(row=1, column=1, sticky="ew", pady=3)
        self._entry(save, "抽样间隔(圈)", "save_every_cycles", "5", 2)

        buttons = ttk.Frame(parent)
        buttons.grid(row=4, column=0, sticky="ew", pady=(10, 0))
        buttons.columnconfigure(0, weight=1)
        buttons.columnconfigure(1, weight=1)
        buttons.columnconfigure(2, weight=1)
        self.start_button = ttk.Button(buttons, text="开始", command=self._start)
        self.stop_button = ttk.Button(buttons, text="停止", command=self._stop, state="disabled")
        self.emergency_button = ttk.Button(buttons, text="紧急结束", command=self._emergency, state="disabled")
        self.start_button.grid(row=0, column=0, sticky="ew")
        self.stop_button.grid(row=0, column=1, sticky="ew", padx=6)
        self.emergency_button.grid(row=0, column=2, sticky="ew")

    def _section(self, parent: ttk.Frame, title: str, row: int) -> ttk.LabelFrame:
        frame = ttk.LabelFrame(parent, text=title, padding=8)
        frame.grid(row=row, column=0, sticky="ew", pady=(0, 8))
        frame.columnconfigure(1, weight=1)
        return frame

    def _entry(
        self,
        parent: ttk.Frame,
        label: str,
        key: str,
        default: str,
        row: int,
        width: int = 12,
    ) -> None:
        var = tk.StringVar(value=default)
        self.vars[key] = var
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w", pady=3)
        ttk.Entry(parent, textvariable=var, width=width).grid(row=row, column=1, sticky="ew", pady=3, padx=(6, 0))

    def _scan_devices(self) -> None:
        if bool(self.vars["simulate"].get()):
            messagebox.showinfo("扫描设备", "当前为模拟模式。取消勾选后可扫描真实 MCS2。")
            return
        try:
            devices = SmarActBackend.find_devices()
        except Exception as exc:
            messagebox.showerror("扫描失败", str(exc))
            return
        if not devices:
            messagebox.showwarning("扫描设备", "未找到 MCS2 设备。")
            return
        self.vars["locator"].set(devices[0])
        messagebox.showinfo("扫描设备", "\n".join(devices))

    def _choose_output_dir(self) -> None:
        path = filedialog.askdirectory(initialdir=self.vars["output_dir"].get() or str(Path.cwd()))
        if path:
            self.vars["output_dir"].set(path)

    def _start(self) -> None:
        if self.runner is not None and self.runner.is_alive():
            return
        try:
            config = self._read_config()
        except ValueError as exc:
            messagebox.showerror("参数错误", str(exc))
            return

        self.samples = []
        self.plot.set_samples([])
        self.log_text.delete("1.0", "end")
        self.runner = MotionRunner(config, self.ui_queue)
        self.runner.start()
        self.start_button.configure(state="disabled")
        self.stop_button.configure(state="normal")
        self.emergency_button.configure(state="normal")

    def _stop(self) -> None:
        if self.runner is not None:
            self.runner.request_stop()

    def _emergency(self) -> None:
        if self.runner is not None:
            self.runner.request_emergency()

    def _read_config(self) -> MotionConfig:
        def get_float(key: str, positive: bool = False, non_negative: bool = False) -> float:
            try:
                value = float(str(self.vars[key].get()).strip())
            except Exception as exc:
                raise ValueError(f"{key} 必须是数字") from exc
            if positive and value <= 0:
                raise ValueError(f"{key} 必须大于 0")
            if non_negative and value < 0:
                raise ValueError(f"{key} 必须大于等于 0")
            return value

        def get_int(key: str, positive: bool = False, non_negative: bool = False) -> int:
            try:
                value = int(float(str(self.vars[key].get()).strip()))
            except Exception as exc:
                raise ValueError(f"{key} 必须是整数") from exc
            if positive and value <= 0:
                raise ValueError(f"{key} 必须大于 0")
            if non_negative and value < 0:
                raise ValueError(f"{key} 必须大于等于 0")
            return value

        x_um = get_float("x_um", positive=True)
        max_abs = get_float("max_abs_position_um", non_negative=True)
        if max_abs > 0 and max_abs <= x_um:
            raise ValueError("最大位移保护必须大于目标 x；若要关闭此保护可填 0。")

        sample_interval = get_float("sample_interval_s", positive=True)
        if sample_interval < 0.01:
            raise ValueError("采样间隔建议不小于 0.01 s。")

        save_mode_label = str(self.vars["save_mode_label"].get())
        save_mode = self.SAVE_LABELS.get(save_mode_label, "sample")

        return MotionConfig(
            locator=str(self.vars["locator"].get()).strip(),
            channel=get_int("channel", non_negative=True),
            simulate=bool(self.vars["simulate"].get()),
            x_um=x_um,
            move_velocity_um_s=get_float("move_velocity_um_s", positive=True),
            return_velocity_um_s=get_float("return_velocity_um_s", positive=True),
            acceleration_um_s2=get_float("acceleration_um_s2", non_negative=True),
            dwell_s=get_float("dwell_s", non_negative=True),
            positive_negative_delay_s=get_float("positive_negative_delay_s", non_negative=True),
            cycle_delay_s=get_float("cycle_delay_s", non_negative=True),
            cycles=get_int("cycles", positive=True),
            sample_interval_s=sample_interval,
            max_abs_position_um=max_abs,
            max_actual_velocity_um_s=get_float("max_actual_velocity_um_s", non_negative=True),
            final_error_um=get_float("final_error_um", non_negative=True),
            hold_error_um=get_float("hold_error_um", non_negative=True),
            max_move_time_s=get_float("max_move_time_s", non_negative=True),
            stuck_timeout_s=get_float("stuck_timeout_s", non_negative=True),
            min_progress_um=get_float("min_progress_um", non_negative=True),
            output_dir=str(self.vars["output_dir"].get()).strip() or str(Path.cwd() / "MCS2_cycle_runs"),
            save_mode=save_mode,
            save_every_cycles=get_int("save_every_cycles", positive=True),
        )

    def _poll_queue(self) -> None:
        try:
            while True:
                item = self.ui_queue.get_nowait()
                kind = item.get("type")
                if kind == "log":
                    self._append_log(item["message"])
                elif kind == "sample":
                    self.samples.append(item["sample"])
                    if len(self.samples) % 2 == 0:
                        self.plot.set_samples(self.samples)
                elif kind == "status":
                    self._update_status(item)
                elif kind == "done":
                    self._handle_done(item)
        except queue.Empty:
            pass
        self.after(100, self._poll_queue)

    def _append_log(self, message: str) -> None:
        self.log_text.insert("end", message + "\n")
        self.log_text.see("end")

    def _update_status(self, item: dict) -> None:
        self.status_cycle.configure(text=f"循环: {item['cycle']}")
        self.status_phase.configure(text=f"阶段: {item['phase']}")
        pos = item.get("position_um")
        vel = item.get("velocity_um_s")
        if pos is not None:
            self.status_pos.configure(text=f"位置: {pos:.6g} um")
        if vel is not None:
            self.status_vel.configure(text=f"速度: {vel:.6g} um/s")

    def _handle_done(self, item: dict) -> None:
        self.plot.set_samples(self.samples)
        self.start_button.configure(state="normal")
        self.stop_button.configure(state="disabled")
        self.emergency_button.configure(state="disabled")
        status = item.get("status", "")
        message = item.get("message", "")
        run_dir = item.get("run_dir", "")
        self._append_log(f"[{now_iso()}] {status}: {message}")
        if run_dir:
            self._append_log(f"[{now_iso()}] 输出目录: {run_dir}")


def main() -> None:
    if len(sys.argv) >= 2 and sys.argv[1] == "--self-test":
        output_path = sys.argv[2] if len(sys.argv) >= 3 else None
        raise SystemExit(run_self_test(output_path))
    app = App()
    app.mainloop()


if __name__ == "__main__":
    main()
