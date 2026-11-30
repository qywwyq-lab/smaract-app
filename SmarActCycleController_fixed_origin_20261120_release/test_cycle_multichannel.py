"""Hardware-free regression suite for the multi-channel application."""
import csv
import io
import json
import queue
import threading
import time
import unittest
from dataclasses import replace
from pathlib import Path
from unittest import mock

from smaract_cycle_multichannel import CycleSession, CycleApp, validate_configs
from smaract_cycle_controller import (
    EmergencyStop, MotionConfig, MotionRunner, PositionSample, SimulatedBackend, SmarActBackend,
)

ROOT = Path(__file__).resolve().parent / "cycle_verification"


def config(channel=0, **changes):
    values = dict(channel=channel, simulate=True, output_dir=str(ROOT), cycles=2,
                  x_um=1.0, move_velocity_um_s=30.0, return_velocity_um_s=30.0,
                  acceleration_um_s2=300.0, dwell_s=.01, positive_negative_delay_s=.01,
                  cycle_delay_s=.01, sample_interval_s=.01, settle_s=0.0,
                  final_error_um=.05, hold_error_um=.1, max_actual_velocity_um_s=200.0,
                  max_abs_position_um=10.0, save_mode="all")
    values.update(changes)
    return MotionConfig(**values)


def rows(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


class DriftBackend(SimulatedBackend):
    """每次回固定起点都故意留下 +0.02 μm，用来检查误差会不会越积越多。"""
    def __init__(self):
        super().__init__()
        self._position_um = self._target_um = 37.0
        self.zero_calls = 0

    def zero(self):
        self.zero_calls += 1
        super().zero()

    def move_abs(self, target_um, velocity_um_s, acceleration_um_s2):
        if target_um == 0:
            target_um = .02
        super().move_abs(target_um, velocity_um_s, acceleration_um_s2)


class FaultBackend(SimulatedBackend):
    def move_abs(self, target_um, velocity_um_s, acceleration_um_s2):
        raise RuntimeError("测试注入：驱动故障")


class HoldingBackend(SimulatedBackend):
    """模拟控制器在到位后继续主动保持，Stop 后才解除。"""
    def __init__(self):
        super().__init__()
        self.holding = True
        self.stop_calls = 0
        self.emergency_stop_calls = 0

    def get_state(self):
        state = super().get_state()
        return state | self.CLOSED_LOOP if self.holding else state

    def stop(self):
        self.stop_calls += 1
        super().stop()
        self.holding = False

    def emergency_stop(self):
        self.emergency_stop_calls += 1
        super().emergency_stop()


class StopFailureBackend(SimulatedBackend):
    """模拟设备拒绝 Stop，用来确认软件不会错误显示“完成”。"""
    def stop(self):
        raise RuntimeError("测试注入：停止命令失败")


class StubbornHoldingBackend(SimulatedBackend):
    """模拟 Stop 返回成功，但控制器的主动保持标志始终不消失。"""
    def __init__(self):
        super().__init__()
        self.stop_calls = 0

    def get_state(self):
        return super().get_state() | self.CLOSED_LOOP

    def stop(self):
        self.stop_calls += 1
        super().stop()


class MovingFlagAfterStopBackend(SimulatedBackend):
    """模拟保持标志已消失，但停止后控制器仍一直报告正在运动。"""
    def __init__(self):
        super().__init__()
        self.force_moving = False

    def stop(self):
        super().stop()
        self.force_moving = True

    def get_state(self):
        state = super().get_state()
        return state | self.ACTIVE if self.force_moving else state


class SessionTests(unittest.TestCase):
    def execute(self, configs, factory=None, stop=False, timeout=15):
        events = queue.Queue()
        session = CycleSession(configs, events, factory)
        session.start()
        if stop:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                try:
                    event = events.get(timeout=.05)
                    if event["type"] == "group" and event["event"] == "开始":
                        break
                except queue.Empty:
                    pass
            else:
                self.fail("未等到组开始事件")
            session.request_stop("测试主动停止")
        session.join(timeout)
        if session.is_alive():
            session.request_stop("测试超时", emergency=True)
            session.join(5)
        self.assertFalse(session.is_alive(), "工作线程未正常退出")
        collected = []
        while not events.empty():
            collected.append(events.get_nowait())
        self.assertEqual(sum(e["type"] == "session_done" for e in collected), 1)
        summary = json.loads((session.run_dir / "summary.json").read_text(encoding="utf-8"))
        return session, summary, collected

    def test_single_channel_group_records(self):
        session, summary, events = self.execute([config(channel=2)])
        self.assertEqual(summary["status"], "完成")
        records = rows(session.run_dir / "channel_2" / "cycle_summary.csv")
        self.assertEqual(len(records), 2)
        self.assertEqual([r["group"] for r in records], ["1", "2"])
        self.assertTrue(all(r["status"] == "完成" and r["started_at"] and r["ended_at"] for r in records))
        self.assertEqual(summary["channel_results"]["2"]["completed_groups"], 2)
        self.assertTrue(any(e["type"] == "sample" for e in events))

    def test_dual_channel_independent_data_and_group_barrier(self):
        session, summary, _ = self.execute([config(0), config(2, move_velocity_um_s=15)])
        self.assertEqual(summary["status"], "完成")
        events = rows(session.run_dir / "group_events.csv")
        for channel in (0, 2):
            folder = session.run_dir / f"channel_{channel}"
            self.assertEqual(len(rows(folder / "cycle_summary.csv")), 2)
            samples = rows(folder / "run_positions.csv")
            self.assertTrue(all(int(r["channel"]) == channel for r in samples))
            self.assertTrue(any(float(r["position_um"]) > .5 for r in samples))
            self.assertTrue(any(float(r["position_um"]) < -.5 for r in samples))
        end1 = max(r["ended_at"] for r in events if r["event"] == "完成" and r["group"] == "1")
        start2 = min(r["started_at"] for r in events if r["event"] == "开始" and r["group"] == "2")
        self.assertGreaterEqual(start2, end1)

    def test_85_groups_fixed_origin_does_not_accumulate_residual(self):
        backend = DriftBackend()
        session, summary, _ = self.execute(
            [config(cycles=85, x_um=.1, move_velocity_um_s=100, return_velocity_um_s=100,
                    max_abs_position_um=1, dwell_s=0, positive_negative_delay_s=0,
                    cycle_delay_s=0, final_error_um=.04, hold_error_um=.04,
                    save_mode="incident")],
            lambda c: backend,
            timeout=30,
        )
        self.assertEqual(summary["status"], "完成")
        records = rows(session.run_dir / "channel_0" / "cycle_summary.csv")
        self.assertEqual(len(records), 85)
        self.assertEqual(backend.zero_calls, 1, "整次任务只能建立一次固定起点")
        self.assertAlmostEqual(float(records[0]["start_position_um"]), 0.0, places=6)
        self.assertAlmostEqual(float(records[0]["end_position_um"]), .02, places=6)
        self.assertAlmostEqual(float(records[-1]["start_position_um"]), .02, places=6)
        self.assertAlmostEqual(float(records[-1]["end_position_um"]), .02, places=6)
        self.assertAlmostEqual(float(records[-1]["end_position_um"]),
                               float(records[0]["end_position_um"]), places=6)
        self.assertTrue(all(r["positive_return_position_um"] and r["negative_return_position_um"]
                            and r["end_position_um"] and r["displacement_um"] for r in records))
        self.assertIn("只建立一次固定起点", summary["position_definition"])
        samples = rows(session.run_dir / "channel_0" / "run_positions.csv")
        self.assertTrue(all(float(r["zero_offset_um"]) == 0.0 for r in samples))
        self.assertTrue(all(float(r["origin_source_position_um"]) == 37.0 for r in samples))

    def test_fault_stops_both_and_preserves_incomplete_group(self):
        backends = {}
        def factory(c):
            b = FaultBackend() if c.channel == 0 else SimulatedBackend()
            backends[c.channel] = b
            return b
        session, summary, events = self.execute([config(0, save_mode="incident"), config(1, save_mode="incident")], factory)
        self.assertEqual(summary["status"], "异常停止")
        self.assertEqual(sum(e["type"] == "alert" for e in events), 1)
        self.assertTrue(all(not b.is_moving(b.get_state()) for b in backends.values()))
        record = rows(session.run_dir / "channel_0" / "cycle_summary.csv")[0]
        self.assertEqual(record["status"], "异常停止")
        self.assertEqual(record["end_position_um"], "")
        self.assertNotEqual(record["stop_position_um"], "")
        self.assertTrue((session.run_dir / "channel_0" / "incidents" / "cycle_0001.csv").exists())

    def test_user_stop_flushes_before_exit(self):
        session, summary, _ = self.execute([config(0, dwell_s=3), config(1, dwell_s=3)], stop=True)
        self.assertEqual(summary["status"], "已停止")
        self.assertIn("主动停止", summary["reason"])
        self.assertTrue((session.run_dir / "group_events.csv").exists())
        records = []
        for channel in (0, 1):
            records += rows(session.run_dir / f"channel_{channel}" / "cycle_summary.csv")
        self.assertTrue(any(r["status"] == "已停止" for r in records))

    def test_stop_during_group_wait_does_not_deadlock(self):
        events = queue.Queue()
        session = CycleSession([config(0), config(1, dwell_s=2)], events)
        session.start()
        deadline = time.monotonic() + 6
        waiting = False
        while time.monotonic() < deadline:
            try:
                event = events.get(timeout=.05)
                if event["type"] == "status" and "等待另一通道" in event["phase"] and event["channel"] == 0:
                    waiting = True
                    break
            except queue.Empty:
                pass
        session.request_stop("在组同步等待期间停止")
        session.join(5)
        self.assertTrue(waiting)
        self.assertFalse(session.is_alive())
        summary = json.loads((session.run_dir / "summary.json").read_text(encoding="utf-8"))
        self.assertEqual(summary["status"], "已停止")

    def test_real_path_shares_one_handle_and_closes_once(self):
        class Ctl:
            class ChannelState:
                ACTIVELY_MOVING = 1
                REFERENCING = 8
                CALIBRATING = 4
            opened = 0
            closed = 0
            @classmethod
            def Open(cls, locator):
                cls.opened += 1
                return 12345
            @classmethod
            def Close(cls, handle):
                assert handle == 12345
                cls.closed += 1
        seen = []
        class FakeReal(SimulatedBackend):
            def __init__(self, locator, channel):
                super().__init__()
                self.ctl = Ctl
                self.channel = channel
                self.handle = None
            def _preflight_channel(self):
                seen.append((self.channel, self.handle))
            def _configure_channel(self, continuous_hold=True):
                pass
        with mock.patch("smaract_cycle_multichannel.SmarActBackend", FakeReal):
            _, summary, _ = self.execute([config(0, simulate=False, cycles=1), config(1, simulate=False, cycles=1)])
        self.assertEqual(summary["status"], "完成")
        self.assertEqual((Ctl.opened, Ctl.closed), (1, 1))
        self.assertEqual(seen, [(0, 12345), (1, 12345)])

    def test_stop_prevents_subsequent_move(self):
        session = CycleSession([config()], queue.Queue())
        from smaract_cycle_multichannel import ChannelBackend
        backend = ChannelBackend(SimulatedBackend(), session)
        session.backends[0] = backend
        session.request_stop("已取消")
        with self.assertRaises(Exception):
            backend.move_abs(1, 1, 1)
        for thread in session.stop_threads:
            thread.join(1)
        self.assertFalse(backend.raw._moving)

    def test_emergency_button_uses_hardware_hard_stop(self):
        session = CycleSession([config()], queue.Queue())
        from smaract_cycle_multichannel import ChannelBackend
        raw = HoldingBackend()
        session.backends[0] = ChannelBackend(raw, session)
        session.request_stop("测试紧急停止", emergency=True)
        for thread in session.stop_threads:
            thread.join(2)
        self.assertEqual(raw.emergency_stop_calls, 1)
        self.assertGreaterEqual(raw.stop_calls, 2, "紧急停止必须执行厂家规定的两次 Stop")
        self.assertFalse(raw.holding)

    def test_emergency_still_sends_second_stop_if_first_reports_error(self):
        class FirstStopFailsOnce(SimulatedBackend):
            def __init__(self):
                super().__init__()
                self.calls = 0
            def stop(self):
                self.calls += 1
                if self.calls == 1:
                    raise RuntimeError("测试注入：第一条 Stop 失败")
                super().stop()
        backend = FirstStopFailsOnce()
        with self.assertRaisesRegex(RuntimeError, "第一次 Stop 失败"):
            backend.emergency_stop()
        self.assertEqual(backend.calls, 2)

    def test_dual_stop_commands_are_both_sent_before_confirmation_wait(self):
        from smaract_cycle_multichannel import ChannelBackend
        sent_at = {}
        class SlowFirst(StubbornHoldingBackend):
            def stop(self):
                sent_at.setdefault(0, time.monotonic())
                super().stop()
        class FastSecond(HoldingBackend):
            def stop(self):
                sent_at.setdefault(1, time.monotonic())
                super().stop()
        session = CycleSession([config(0), config(1)], queue.Queue())
        session.backends[0] = ChannelBackend(SlowFirst(), session)
        session.backends[1] = ChannelBackend(FastSecond(), session)
        session.stop_all()
        self.assertIn(0, sent_at)
        self.assertIn(1, sent_at)
        self.assertLess(sent_at[1] - sent_at[0], .25,
                        "右侧通道不能等左侧两秒确认结束后才收到停止命令")

    def test_normal_completion_releases_continuous_hold(self):
        backend = HoldingBackend()
        _, summary, _ = self.execute([config(cycles=1)], lambda c: backend)
        self.assertEqual(summary["status"], "完成")
        self.assertGreaterEqual(backend.stop_calls, 1)
        self.assertFalse(backend.holding)

    def test_stop_failure_cannot_be_reported_as_complete(self):
        _, summary, _ = self.execute([config(cycles=1)], lambda c: StopFailureBackend())
        self.assertEqual(summary["status"], "异常停止")
        self.assertIn("停止或释放位置保持失败", summary["reason"])

    def test_hold_flag_that_never_clears_cannot_be_reported_as_complete(self):
        backend = StubbornHoldingBackend()
        _, summary, _ = self.execute([config(cycles=1)], lambda c: backend)
        self.assertEqual(summary["status"], "异常停止")
        self.assertIn("仍在运动或主动保持位置", summary["reason"])
        self.assertGreaterEqual(backend.stop_calls, 2)

    def test_moving_flag_that_never_clears_cannot_be_reported_as_complete(self):
        _, summary, _ = self.execute([config(cycles=1)], lambda c: MovingFlagAfterStopBackend())
        self.assertEqual(summary["status"], "异常停止")
        self.assertIn("仍在运动或主动保持位置", summary["reason"])

    def test_duplicate_and_nonfinite_parameters_rejected(self):
        for cfgs in ([config(0), config(0)], [config(x_um=float("nan"))],
                     [config(move_velocity_um_s=float("inf"))], [config(channel=-1)],
                     [config(cycles=1.5)], [config(sample_interval_s=0)],
                     [config(move_velocity_um_s=201)], [config(x_um=11)],
                     [config(max_abs_position_um=0)], [config(max_actual_velocity_um_s=0)],
                     [config(final_error_um=0)], [config(hold_error_um=0)],
                     [config(final_error_um=1)], [config(hold_error_um=1)],
                     [config(final_error_um=1.1)],
                     [config(x_um=9.98, final_error_um=.05, hold_error_um=.05,
                             max_abs_position_um=10)]):
            with self.subTest(configs=cfgs):
                with self.assertRaises(ValueError):
                    validate_configs(cfgs)

    def test_previous_crash_hold_is_stopped_before_new_origin(self):
        actions = []
        class Ctl:
            class ChannelState:
                ACTIVELY_MOVING = 1
                CLOSED_LOOP_ACTIVE = 2
                REFERENCING = 8
                CALIBRATING = 4
            @staticmethod
            def Open(locator):
                return 987
            @staticmethod
            def Close(handle):
                pass
        class FakeReal(SimulatedBackend):
            def __init__(self, locator, channel):
                super().__init__()
                self.ctl, self.channel, self.handle = Ctl, channel, None
                self.old_hold = True
            def _preflight_channel(self):
                pass
            def _configure_channel(self, continuous_hold=True):
                pass
            def get_state(self):
                state = super().get_state()
                return state | self.CLOSED_LOOP if self.old_hold else state
            def stop(self):
                actions.append("stop_old_hold")
                self.old_hold = False
                super().stop()
            def zero(self):
                actions.append("establish_origin")
                super().zero()
        with mock.patch("smaract_cycle_multichannel.SmarActBackend", FakeReal):
            _, summary, _ = self.execute([config(simulate=False, cycles=1)])
        self.assertEqual(summary["status"], "完成")
        self.assertLess(actions.index("stop_old_hold"), actions.index("establish_origin"))

    def test_previous_crash_hold_that_will_not_clear_rejects_new_origin(self):
        actions = []
        class Ctl:
            class ChannelState:
                ACTIVELY_MOVING = 1
                CLOSED_LOOP_ACTIVE = 2
                REFERENCING = 8
                CALIBRATING = 4
            @staticmethod
            def Open(locator):
                return 654
            @staticmethod
            def Close(handle):
                pass
        class FakeReal(StubbornHoldingBackend):
            def __init__(self, locator, channel):
                super().__init__()
                self.ctl, self.channel, self.handle = Ctl, channel, None
            def _preflight_channel(self):
                pass
            def _configure_channel(self, continuous_hold=True):
                pass
            def zero(self):
                actions.append("establish_origin")
                super().zero()
        with mock.patch("smaract_cycle_multichannel.SmarActBackend", FakeReal):
            _, summary, _ = self.execute([config(simulate=False, cycles=1)])
        self.assertEqual(summary["status"], "异常停止")
        self.assertIn("仍在运动或主动保持位置", summary["reason"])
        self.assertNotIn("establish_origin", actions)

    def test_failed_open_starts_no_channel(self):
        opened = []
        class BadOpen(SimulatedBackend):
            def open(self):
                raise RuntimeError("测试连接失败")
        def factory(c):
            backend = SimulatedBackend() if c.channel == 0 else BadOpen()
            opened.append(backend)
            return backend
        session, summary, _ = self.execute([config(0), config(1)], factory)
        self.assertEqual(summary["status"], "异常停止")
        self.assertEqual(len(session.runners), 0)
        self.assertTrue(all(not b._moving for b in opened))

    def test_sample_mode_keeps_all_group_summaries(self):
        session, summary, _ = self.execute([config(cycles=3, save_mode="sample", save_every_cycles=5)])
        folder = session.run_dir / "channel_0"
        self.assertEqual(summary["status"], "完成")
        self.assertEqual(len(rows(folder / "cycle_summary.csv")), 3)
        self.assertTrue((folder / "cycles" / "cycle_0001.csv").exists())
        self.assertFalse((folder / "cycles" / "cycle_0002.csv").exists())
        self.assertTrue((folder / "cycles" / "cycle_0003.csv").exists())
        self.assertEqual({r["cycle"] for r in rows(folder / "run_positions.csv")}, {"0", "1", "2", "3"})

    def test_waiting_position_error_is_not_skipped(self):
        runner = MotionRunner(config(hold_error_um=.1), queue.Queue())
        sample = PositionSample("2026-01-01T00:00:00", 1.0, 1, "等待另一通道完成本组",
                                0.0, .2, 0.0, 0, "IN_POSITION")
        with self.assertRaisesRegex(EmergencyStop, "等待另一通道.*超过允许值"):
            runner._check_stationary_error(sample, 0.0)

    def test_piezo_hold_is_enabled_indefinitely(self):
        class FakeCtl:
            TRUE = 1
            HOLD_TIME_INFINITE = -1
            class Property:
                MOVE_MODE = 1
                AMPLIFIER_ENABLED = 2
                CHANNEL_TYPE = 3
                MAX_CL_FREQUENCY = 4
                HOLD_TIME = 5
            class MoveMode:
                CL_ABSOLUTE = 10
            class ChannelModuleType:
                STICK_SLIP_PIEZO_DRIVER = 20
                PIEZO_SCANNER_DRIVER = 21
            def __init__(self, channel_type):
                self.channel_type = channel_type
                self.values = {}
                self.writes = []
            def SetProperty_i32(self, handle, channel, prop, value):
                self.writes.append((prop, value))
                self.values[prop] = value
            def GetProperty_i32(self, handle, channel, prop):
                if prop == self.Property.CHANNEL_TYPE:
                    return self.channel_type
                return self.values[prop]

        for channel_type in (20, 21):
            with self.subTest(channel_type=channel_type):
                backend = object.__new__(SmarActBackend)
                backend.ctl = FakeCtl(channel_type)
                backend.channel = 0
                backend.handle = 123
                backend.hold_mode_text = ""
                backend._configure_channel(True)
                self.assertIn((backend.ctl.Property.HOLD_TIME, backend.ctl.HOLD_TIME_INFINITE),
                              backend.ctl.writes)
                self.assertIn("已开启", backend.hold_mode_text)

        class BrokenHoldCtl(FakeCtl):
            def SetProperty_i32(self, handle, channel, prop, value):
                if prop == self.Property.HOLD_TIME:
                    raise RuntimeError("测试注入：保持设置失败")
                super().SetProperty_i32(handle, channel, prop, value)

        backend = object.__new__(SmarActBackend)
        backend.ctl = BrokenHoldCtl(20)
        backend.channel = 0
        backend.handle = 123
        backend.hold_mode_text = ""
        with self.assertRaisesRegex(RuntimeError, "无法设置到位后主动保持"):
            backend._configure_channel(True)


class GuiTests(unittest.TestCase):
    def setUp(self):
        self.app = CycleApp()
        self.app.dialogs = False
        self.app.withdraw()
        self.app.simulate.set(True)

    def tearDown(self):
        if self.app.session and self.app.session.is_alive():
            self.app.session.request_stop("测试结束")
            self.app.session.join(5)
        self.app.destroy()

    def test_small_screen_scroll_footer_and_two_columns(self):
        a = self.app
        a.deiconify()
        for width, height in ((760, 520), (1024, 600), (1366, 680), (1920, 1000)):
            a.geometry(f"{width}x{height}+0+0")
            a.mode.set("双通道")
            a._mode_changed()
            a.update()
            self.assertEqual(bool(a.header_hint.winfo_ismapped()), width >= 900)
            self.assertGreater(a.monitors[1].winfo_x(), a.monitors[0].winfo_x())
            self.assertLessEqual(a.emergency_button.winfo_rooty() + a.emergency_button.winfo_height(), a.winfo_rooty() + a.winfo_height())
            self.assertTrue(a.stop_button.winfo_ismapped())
            a.tabs.select(a.settings)
            a.update()
            last = a.channel_boxes[1].winfo_children()[-1]
            self.assertTrue(last.winfo_ismapped())
            before = a.settings.canvas.yview()
            last.event_generate("<MouseWheel>", delta=-120)
            a.update()
            after = a.settings.canvas.yview()
            self.assertGreaterEqual(after[0], before[0])
            a.settings.canvas.yview_moveto(1)
            a.update()
            self.assertAlmostEqual(a.settings.canvas.yview()[1], 1.0)
            a.tabs.select(a.monitor)
        a.mode.set("单通道")
        a._mode_changed()
        a.update()
        self.assertFalse(a.monitors[1].winfo_ismapped())

    def test_gui_dual_run_events_display_before_and_after(self):
        a = self.app
        a.mode.set("双通道")
        a._mode_changed()
        a.total.set("1")
        a.output_dir.set(str(ROOT))
        a.sample_interval.set("0.01")
        for fields in a.channel_fields:
            for key, value in {"x_um": "1", "dwell_s": "0", "positive_negative_delay_s": "0",
                               "cycle_delay_s": "0", "move_velocity_um_s": "50"}.items():
                fields[key].set(value)
        a._start()
        deadline = time.monotonic() + 12
        while time.monotonic() < deadline:
            a.update()
            if a.session and not a.session.is_alive() and a.events.empty():
                break
            time.sleep(.02)
        self.assertFalse(a.session.is_alive())
        for panel in a.monitors:
            self.assertEqual(panel.current_group, 1)
            self.assertEqual(panel.last_completed, 1)
            self.assertNotEqual(panel.values["before"].get(), "—")
            self.assertNotEqual(panel.values["after"].get(), "—")
            self.assertEqual(len(panel.table.get_children()), 1)
        self.assertIn("完成", a.status.get())

    def test_simple_inputs_fill_technical_values_automatically(self):
        fields = self.app.channel_fields[0]
        fields["move_velocity_um_s"].set("23")
        fields["final_error_um"].set("0.3")
        configs = self.app._read_configs()
        self.assertEqual(configs[0].move_velocity_um_s, 23)
        self.assertEqual(configs[0].return_velocity_um_s, 23)
        self.assertEqual(configs[0].final_error_um, .3)
        self.assertEqual(configs[0].hold_error_um, .3)
        self.assertTrue(configs[0].continuous_hold)

    def test_red_emergency_button_requests_hard_stop(self):
        calls = []
        class FakeSession:
            @staticmethod
            def is_alive():
                return True
            @staticmethod
            def request_stop(reason="用户停止全部循环", emergency=False):
                calls.append((reason, emergency))
        self.app.session = FakeSession()
        self.app.emergency_button.configure(state="normal")
        self.app.emergency_button.invoke()
        self.app.session = None
        self.assertEqual(calls, [("用户停止全部循环", True)])


def run_suite(output_dir):
    global ROOT
    ROOT = Path(output_dir).resolve()
    ROOT.mkdir(parents=True, exist_ok=True)
    suite = unittest.TestSuite()
    suite.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(SessionTests))
    suite.addTests(unittest.defaultTestLoader.loadTestsFromTestCase(GuiTests))
    log = io.StringIO()
    result = unittest.TextTestRunner(stream=log, verbosity=2).run(suite)
    report = {"ok": result.wasSuccessful(), "tests": result.testsRun,
              "failures": len(result.failures), "errors": len(result.errors), "details": log.getvalue()}
    (ROOT / "verification.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    if sys_stdout_available():
        print(log.getvalue())
    return 0 if result.wasSuccessful() else 1


def sys_stdout_available():
    import sys
    return sys.stdout is not None


if __name__ == "__main__":
    import sys
    raise SystemExit(run_suite(Path(sys.argv[1]) if len(sys.argv) > 1 else ROOT))
