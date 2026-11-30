"""
这是“固定起点版”与本次问题直接有关的代码，逐行用白话解释。

它是一份给人阅读的代码副本，不是启动软件的入口。直接运行它不会连接控制器，
也不会移动位移台。真正运行的完整代码在：
    I:\smaract_cycle_controller.py
    I:\smaract_cycle_multichannel.py

文件里的 Explanation 类名只是把相关代码分组，方便阅读；正式源码没有这些外壳名字。
每个函数里的实际语句都从正式源码复制，另加了逐行白话注释。

先说明 HOLD_TIME：
    它不是“端点停留几秒”。
    它表示位移台到达目标后，控制器是否继续读取位置并纠正小偏移。
    HOLD_TIME_INFINITE 的意思是持续保持，直到软件发送停止命令。
    新版会自动设置，不需要用户输入这个英文参数。
"""

from __future__ import annotations  # 让下面的类型名称只用于阅读，不要求本说明文件真的加载控制器代码。

import time  # 下面的安全停止代码用它计算最多等待两秒，不会无限卡住界面。


class ControllerSettingExplanation:  # 这一段对应真实控制器开始运行前的设置。
    def _configure_channel(self, continuous_hold: bool = True) -> None:  # continuous_hold=True 表示自动开启“到位后持续保持”。
        # ctl 是厂家提供的控制器操作工具，ch 是这次要使用的通道号。
        ctl = self.ctl  # 取出厂家提供的控制器操作工具，下面不用每行都写很长的 self.ctl。
        ch = self.channel  # 取出当前通道号，例如通道 0。
        # 每一次 Move 命令都按“带位置反馈的绝对位置移动”执行。
        ctl.SetProperty_i32(self.handle, ch, ctl.Property.MOVE_MODE, ctl.MoveMode.CL_ABSOLUTE)  # 告诉控制器：移动时使用位置反馈，并按固定坐标寻找目标。
        # 有些驱动需要先打开功率输出；不支持这个设置的驱动会跳过。
        try:  # 尝试打开驱动输出。
            ctl.SetProperty_i32(self.handle, ch, ctl.Property.AMPLIFIER_ENABLED, ctl.TRUE)  # 打开当前通道的驱动输出。
        except Exception:  # 某些驱动没有这个开关时会来到这里。
            pass  # 没有这个开关不代表位置保持失败，所以继续检查真正重要的保持设置。

        # 驱动类型决定是否支持厂家提供的“到位后主动保持”设置。
        try:  # 先读取当前通道是哪一种驱动。
            channel_type = ctl.GetProperty_i32(self.handle, ch, ctl.Property.CHANNEL_TYPE)  # 取得粘滑式压电、压电扫描或其他驱动类型。
        except Exception as exc:  # 连驱动类型都读不到，就无法确认怎样安全设置保持。
            raise RuntimeError(f"通道 {ch} 无法读取驱动类型，不能确认到位保持设置：{exc}") from exc  # 在位移台运动前停止启动流程，并把原因说清楚。

        # 粘滑式压电驱动沿用厂家示例建议的最高闭环驱动频率。
        if channel_type == ctl.ChannelModuleType.STICK_SLIP_PIEZO_DRIVER:  # 只有粘滑式压电驱动进入这里。
            ctl.SetProperty_i32(self.handle, ch, ctl.Property.MAX_CL_FREQUENCY, 6000)  # 将最高闭环驱动频率设成厂家示例中的 6000 Hz。

        piezo_types = (  # 把支持 HOLD_TIME 的两类压电驱动放在一起。
            ctl.ChannelModuleType.STICK_SLIP_PIEZO_DRIVER,  # 第一类：粘滑式压电驱动。
            ctl.ChannelModuleType.PIEZO_SCANNER_DRIVER,  # 第二类：压电扫描驱动。
        )
        if channel_type in piezo_types:  # 当前通道属于上述两类之一时设置主动保持。
            # HOLD_TIME 不是端点停留时间；它决定到位后控制器是否继续纠正位置。
            hold_value = ctl.HOLD_TIME_INFINITE if continuous_hold else 0  # 正常使用时选择持续保持；只有明确关闭时才写 0。
            try:  # 写入设置后马上读回来，确认控制器确实接受了设置。
                ctl.SetProperty_i32(self.handle, ch, ctl.Property.HOLD_TIME, hold_value)  # 把“持续保持”写给控制器。
                confirmed = ctl.GetProperty_i32(self.handle, ch, ctl.Property.HOLD_TIME)  # 再从控制器读回真实设置值。
            except Exception as exc:  # 写入或读回失败都会来到这里。
                raise RuntimeError(f"通道 {ch} 无法设置到位后主动保持：{exc}") from exc  # 不允许在保持状态不明时开始移动。
            if int(confirmed) != int(hold_value):  # 比较想写入的值和控制器实际返回的值。
                raise RuntimeError(  # 两个值不一样就停止，不能在界面上假装已经开启。
                    f"通道 {ch} 的到位保持设置没有生效：写入 {hold_value}，读回 {confirmed}。"  # 把写入值和读回值一起告诉用户。
                )
            self.hold_mode_text = (  # 准备一段说人话的状态，写入运行日志。
                "到位后主动保持已开启（控制器会持续根据位置反馈纠正）"  # 正常运行时显示这句话。
                if continuous_hold else "到位后主动保持已关闭"  # 只有程序明确关闭时显示这句话。
            )
        else:  # 电磁等其他驱动不使用压电驱动的 HOLD_TIME 设置。
            # 其他驱动不使用这个压电保持时间，由驱动本身的闭环方式负责位置控制。
            self.hold_mode_text = "该驱动不使用压电保持时间，按驱动自身闭环方式工作"  # 日志明确说明没有漏设，而是工作方式不同。

    def _clear_previous_hold_before_origin(self) -> bool:  # 新任务建立零点前，先处理上次异常退出可能留下的保持状态。
        # 先读取当前状态，避免在设备仍运动、寻零或校准时改写当前位置坐标。
        state = self.get_state()  # 从控制器读取此刻的真实工作状态。
        busy_names = ("ACTIVELY_MOVING", "REFERENCING", "CALIBRATING")  # 这三种状态都不允许直接建立新零点。
        busy_bits = sum(int(getattr(self.ctl.ChannelState, name, 0)) for name in busy_names)  # 把厂家给出的三个状态标记合并起来检查。
        if state & busy_bits:  # 只要三个状态中有一个正在发生，就拒绝继续。
            raise RuntimeError(  # 在任何坐标改写之前停止启动流程。
                f"通道 {self.channel} 正在运动、寻零或校准，请先停止其他控制软件。"  # 用普通中文告诉用户怎样处理。
            )
        # CLOSED_LOOP_ACTIVE 表示旧任务可能仍在主动保持位置；不能直接把它写成新零点。
        if not self.is_closed_loop_active(state):  # 没有发现旧保持时不用发送多余的停止命令。
            return False  # 返回“没有清理旧保持”，只用于写日志或测试。
        self.stop()  # 发现旧保持后先发一次正常停止命令。
        deadline = time.monotonic() + 2.0  # 最多等两秒，避免控制器没有回应时软件一直卡住。
        while time.monotonic() < deadline:  # 在两秒期限内反复确认保持状态是否真的消失。
            time.sleep(0.05)  # 每 0.05 秒读取一次，既及时又避免过多访问控制器。
            state = self.get_state()  # 重新读取控制器状态，不能只相信命令已经发出。
            if not self.is_moving(state) and not self.is_closed_loop_active(state):  # 同时确认既不运动，也不再主动保持位置。
                return True  # 返回“旧保持已经安全关闭”，此后才允许建立固定起点。
        raise RuntimeError(  # 两秒后仍在保持就拒绝运行，不把危险状态伪装成成功。
            f"通道 {self.channel} 上一次运行留下的位置保持无法关闭，已拒绝建立新起点。"  # 告诉用户具体是哪个通道。
        )


class ProtectionInputExplanation:  # 这一段是连接设备以前执行的保护参数检查。
    def check_one_channel(self, c) -> None:  # c 代表某一个通道最终要使用的参数。
        if min(c.x_um, c.move_velocity_um_s, c.return_velocity_um_s) <= 0:  # 移动距离或速度为零时无法执行正常循环。
            raise ValueError(f"通道 {c.channel}：移动距离和移动速度必须大于 0。")  # 不连接设备，直接提示修改输入。
        if c.max_abs_position_um <= 0:  # 最大位移保护填零会等于关闭保护，因此新版不再允许。
            raise ValueError(f"通道 {c.channel}：离起点最远允许距离必须大于 0，不能用 0 关闭保护。")  # 明确说明零不是安全值。
        if c.max_actual_velocity_um_s <= 0:  # 实际速度保护也不能填零关闭。
            raise ValueError(f"通道 {c.channel}：实际速度保护值必须大于 0，不能用 0 关闭保护。")  # 在运行前指出问题。
        if c.final_error_um <= 0 or c.hold_error_um <= 0:  # 到位检查和等待保持检查都必须有正数范围。
            raise ValueError(f"通道 {c.channel}：允许位置误差必须大于 0，不能用 0 关闭检查。")  # 防止软件失去反馈误差检查。
        if c.final_error_um >= c.x_um or c.hold_error_um >= c.x_um:  # 允许误差若大于移动距离，不移动也可能被误判为到位。
            raise ValueError(f"通道 {c.channel}：允许位置误差必须小于单边移动距离。")  # 强制误差小于实际移动量。
        if c.x_um + max(c.final_error_um, c.hold_error_um) > c.max_abs_position_um:  # 最远安全范围还要容纳目标附近允许的小误差。
            raise ValueError(  # 安全范围不足时不发送任何运动命令。
                f"通道 {c.channel}：离起点最远允许距离必须覆盖移动距离和允许误差。"  # 告诉用户应该增大范围或减小距离。
            )
        if max(c.move_velocity_um_s, c.return_velocity_um_s) > c.max_actual_velocity_um_s:  # 设定速度本身不能高过实际速度保护值。
            raise ValueError(f"通道 {c.channel}：设定速度不能超过反馈速度保护值。")  # 避免一开始就触发速度保护。


class StopSafetyExplanation:  # 这一段说明普通停止、紧急停止以及保持释放确认的区别。
    def _record_stop_failure(self, message: str) -> None:  # 保存停止失败原因，最终结果不能再显示“完成”。
        with self.stop_failure_lock:  # 双通道可能同时报告错误，这里防止两边同时改同一个列表。
            if message not in self.stop_failures:  # 同一条错误只保留一次，避免界面重复刷屏。
                self.stop_failures.append(message)  # 把错误留到整次任务结束时统一处理。

    def _confirm_hold_released(self, raw, channel: int) -> None:  # raw 是直接控制该通道的部分，channel 是界面上显示的通道号。
        # 先让正常减速结束；如果设备已经静止但仍在保持，再补一次 Stop 退出保持。
        deadline = time.monotonic() + 2.0  # 最多等两秒，控制器无响应时要明确报错。
        second_stop_sent = False  # 记录是否已经补发过第二次停止，避免无限重复发送。
        while True:  # 持续读取真实状态，直到保持解除或等待超时。
            # 每次只在读写控制器的短暂瞬间加锁，不能阻塞另一个通道的紧急停止命令。
            with self.io_lock:  # 只在这一小次读取期间独占控制器连接。
                state = raw.get_state()  # 读取通道当前状态。
            moving = raw.is_moving(state)  # 单独记下控制器是否仍报告正在运动。
            holding = raw.is_closed_loop_active(state)  # 单独记下是否仍在主动纠正位置。
            if not moving and not holding:  # 两个状态都消失才是真正停止，不能只检查其中一个。
                return  # 已安全停止并解除保持，可以关闭连接或结束任务。
            if not moving and holding and not second_stop_sent:  # 减速结束但仍保持时才补发一次停止。
                with self.io_lock:  # 发送命令的短暂瞬间独占控制器连接。
                    raw.stop()  # 第二次停止用于退出剩余保持；此时设备已经静止，不会制造新的移动。
                second_stop_sent = True  # 记住已经补发，后面只继续确认状态。
            if time.monotonic() >= deadline:  # 两秒后控制器仍报告运动或保持。
                raise RuntimeError(f"通道 {channel} 发送停止命令后仍在运动或主动保持位置")  # 不能显示“完成”，必须提示用户检查设备。
            time.sleep(0.05)  # 每 0.05 秒重新确认一次。

    def stop_all(self, emergency: bool = False) -> list[str]:  # emergency=True 代表用户按了红色紧急停止或程序发现严重错误。
        failures = []  # 收集所有停止失败原因，最终界面会显示“异常停止”。
        issued = []  # 保存已经收到停止命令的通道，稍后再逐个确认状态。
        # 先把停止命令发给所有通道，再逐个确认；不能让后一个通道等前一个通道两秒。
        with self.io_lock:  # 单通道或双通道依次访问同一个控制器，避免命令互相冲突。
            for channel, backend in self.backends.items():  # 对所有已连接通道逐个停止。
                try:  # 停止某个通道失败时仍要继续尝试停止另一个通道。
                    # 紧急路径明确执行两次 Stop；普通路径先正常减速停止。
                    if emergency:  # 红色紧急停止和硬件故障进入这里。
                        backend.raw.emergency_stop()  # 按厂家说明连续执行两次 Stop，实现立即硬停止。
                    else:  # 正常结束或普通停止进入这里。
                        backend.raw.stop()  # 先执行一次正常减速停止。
                    issued.append((channel, backend.raw))  # 先记下已发命令的通道，不在这里等待两秒。
                except Exception as exc:  # 停止命令失败或状态一直没有解除时进入这里。
                    message = f"通道 {channel} 停止或释放位置保持失败：{exc}"  # 准备一条普通中文错误信息。
                    failures.append(message)  # 保存到这次停止的返回结果里。
                    self._record_stop_failure(message)  # 同时保存到整次任务结果，禁止最终状态显示“完成”。
                    self.events.put({"type": "log", "channel": channel,  # 把失败信息送到界面日志。
                                     "message": f"[{now_iso()}] {message}"})  # 日志同时写明发生时间。
        # 所有通道都已经收到停止命令后，再读取状态确认保持是否真正解除。
        for channel, raw in issued:  # 逐个处理刚才成功收到停止命令的通道。
            try:  # 某个通道确认失败时仍继续确认其他通道。
                self._confirm_hold_released(raw, channel)  # 同时确认“已不运动”和“已不保持”。
            except Exception as exc:  # 两秒后仍未真正停止时进入这里。
                message = f"通道 {channel} 停止或释放位置保持失败：{exc}"  # 生成具体通道的错误原因。
                failures.append(message)  # 加入本次停止返回结果。
                self._record_stop_failure(message)  # 加入整次任务结果，最后强制显示异常。
                self.events.put({"type": "log", "channel": channel,  # 把错误送到界面日志。
                                 "message": f"[{now_iso()}] {message}"})  # 同时记录发生时间。
        return failures  # 返回所有失败通道，方便测试和调用者继续处理。


class HardwareEmergencyStopExplanation:  # 这是红色“紧急停止”按钮最终调用的硬件动作。
    def emergency_stop(self) -> None:  # 厂家说明启用加速度控制时，两次 Stop 才是立即硬停止。
        # 即使第一条命令报错，也要继续尝试第二条，不能在紧急情况下半途放弃。
        errors = []  # 先准备一个列表，保存控制器返回的失败原因。
        try:  # 尝试发送第一条停止命令。
            self.stop()  # 第一次 Stop 先要求设备停止当前运动。
        except Exception as exc:  # 第一条命令失败时仍不能跳过第二条。
            errors.append(f"第一次 Stop 失败：{exc}")  # 记下真实错误，稍后一起报告。
        time.sleep(0.05)  # 留出 0.05 秒让控制器收到并处理第一条命令。
        try:  # 无论第一条是否成功，都继续尝试第二条。
            self.stop()  # 第二次 Stop 明确取消减速过程，执行紧急硬停止。
        except Exception as exc:  # 第二条命令失败时记录下来。
            errors.append(f"第二次 Stop 失败：{exc}")  # 保存第二次失败原因。
        if errors:  # 任何一条停止命令失败都不能显示为正常成功。
            raise RuntimeError("；".join(errors))  # 把所有失败原因合成一条清楚的提示。


class MultiChannelStartupExplanation:  # 这是单/双通道正式程序连接设备和处理旧保持的完整代码。
    def _open_channels(self) -> None:  # 在任何通道设零或移动前执行。
        cfg = self.configs[0]  # 两个通道共用同一台控制器和设备地址，所以先取第一份公共设置。
        if cfg.simulate:  # 演示模式不会连接真实位移台。
            for config in self.configs:  # 单通道循环一次，双通道循环两次。
                self.check_abort()  # 用户已按停止时不再创建演示通道。
                raw = self.backend_factory(config) if self.backend_factory else SimulatedBackend()  # 测试可传入指定设备，否则使用内置演示设备。
                raw.open()  # 初始化当前演示通道。
                self.backends[config.channel] = ChannelBackend(raw, self)  # 保存当前通道，并加上“固定起点只能建立一次”的保护。
            return  # 演示通道准备完成，不执行下面的真实连接代码。
        self.owner = SmarActBackend(cfg.locator, cfg.channel)  # 创建厂家控制工具，先不发送移动命令。
        ctl = self.owner.ctl  # 取出厂家提供的控制器操作工具。
        locator = cfg.locator.strip()  # 读取用户选择的设备地址，并去掉前后空格。
        if not locator or locator.lower() == "auto":  # 地址为空或填写 auto 时自动扫描设备。
            devices = self.owner.find_devices()  # 请求厂家驱动列出当前能找到的控制器。
            if not devices:  # 一个控制器也没有找到时不能继续。
                raise RuntimeError("未找到 MCS2，请检查电源、连接与驱动。")  # 在设零和运动前停止启动流程。
            locator = devices[0]  # 自动模式使用找到的第一台控制器。
        self.device_handle = ctl.Open(locator)  # 只打开一次控制器连接，两个通道共用它。
        # 所有选中通道都必须先检查通过，之后才能设置参数或开始运动。
        for config in self.configs:  # 先检查所有选中通道；任何一个失败都不让另一边先移动。
            self.check_abort()  # 连接准备期间也响应停止按钮。
            raw = SmarActBackend(locator, config.channel)  # 为当前通道建立直接控制部分。
            raw.handle = self.device_handle  # 让当前通道使用刚才打开的同一个控制器连接。
            raw._preflight_channel()  # 检查通道存在、传感器存在并且位置可以读取。
            state = raw.get_state()  # 读取开始前的真实通道状态。
            if state & (int(ctl.ChannelState.ACTIVELY_MOVING) | int(ctl.ChannelState.REFERENCING)  # 检查是否正在运动或寻零。
                        | int(ctl.ChannelState.CALIBRATING)):  # 同时检查是否正在校准。
                raise RuntimeError(f"通道 {config.channel} 正在运动或寻零，请停止其他控制软件后再启动。")  # 忙碌时拒绝改写坐标。
            # 上次程序若异常退出，控制器可能仍在保持旧位置；必须先关闭它才能建立新起点。
            if raw.is_closed_loop_active(state):  # 发现仍有主动位置保持，可能来自上次任务或其他控制软件。
                self.log("发现上一次运行留下的位置保持，正在先安全关闭。", config.channel)  # 把处理过程告诉用户。
                raw.stop()  # 先发送停止命令解除旧保持。
                self._confirm_hold_released(raw, config.channel)  # 读回状态，确认既不运动也不保持。
                self.log("上一次运行留下的位置保持已关闭，可以建立本次固定起点。", config.channel)  # 明确记录清理成功。
            self.backends[config.channel] = ChannelBackend(raw, self)  # 保存检查通过的通道，并加上一次设零保护。
        for config in self.configs:  # 所有通道都检查通过后，再逐个设置闭环运动和到位保持。
            self.check_abort()  # 设置期间仍响应停止按钮。
            backend = self.backends[config.channel]  # 取出当前通道。
            backend.raw._configure_channel(config.continuous_hold)  # 设置带反馈的绝对移动，并自动开启持续保持。
            hold_text = getattr(backend.raw, "hold_mode_text", "到位保持设置已完成")  # 读取控制器返回的保持方式说明。
            self.log(f"通道 {config.channel}：{hold_text}")  # 把每个通道的保持方式写入日志。
        self.log(f"控制器已连接：{locator}，通道 {list(self.backends)}")  # 最后记录真实设备地址和已连接通道。


class SingleChannelReleaseExplanation:  # 旧单通道入口也会在显示完成前确认设备真正停住。
    def _release_position_hold(self, backend: StageBackend) -> None:  # backend 是这个通道的直接控制部分。
        # 第一次 Stop 用于正常减速并取消到位保持；设备已经静止时不会造成新的移动。
        backend.stop()  # 先发送一次正常停止命令。
        deadline = time.monotonic() + 2.0  # 最多等待两秒，控制器不回应时明确报错。
        second_stop_sent = False  # 记住是否已经补发过一次停止。
        while True:  # 持续确认运动和保持两个状态。
            state = backend.get_state()  # 读取控制器当前状态。
            moving = backend.is_moving(state)  # 判断是否仍在运动。
            holding = backend.is_closed_loop_active(state)  # 判断是否仍在主动保持位置。
            if not moving and not holding:  # 两个状态都消失才算真正结束。
                return  # 已安全停止，可以关闭连接并向界面报告结果。
            # 如果减速已经结束但保持仍未退出，再发一次 Stop，只用于退出剩余的保持状态。
            if not moving and holding and not second_stop_sent:  # 静止但仍保持，并且还没有补发过。
                backend.stop()  # 再发一次停止来解除剩余保持。
                second_stop_sent = True  # 后面只继续读状态，不无限发送命令。
            if time.monotonic() >= deadline:  # 两秒后仍未真正结束。
                raise RuntimeError("发送停止命令后，控制器仍报告正在运动或主动保持位置")  # 最终结果改为异常停止。
            time.sleep(0.05)  # 每 0.05 秒重新确认一次。


class FinalResultExplanation:  # 这是正式单/双通道程序从启动到最终报告结果的完整主流程。
    def run(self) -> None:  # 用户点击开始后，负责准备、等待通道运行、停止设备和保存最终结果。
        status = "完成"  # 先准备正常结果；任何错误都会在下面改成相应状态。
        final_message = "所有循环组已完成。"  # 正常结束时显示的说明。
        try:  # 运行准备和等待通道工作的主要部分。
            root = Path(self.configs[0].output_dir).expanduser()  # 读取并展开用户选择的数据目录。
            root.mkdir(parents=True, exist_ok=True)  # 目录不存在时创建；已有目录不会被删除。
            self.run_dir = root / ("run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))  # 为本次运行生成不重复的文件夹名。
            self.run_dir.mkdir()  # 创建本次运行专用文件夹。
            self.group_events = CsvStream(self.run_dir / "group_events.csv", EVENT_FIELDS)  # 建立每组开始、完成和停止事件表。
            self._write_summary("运行中", "")  # 先写一份运行中摘要，意外断电后也能知道任务已经开始。
            self.events.put({"type": "session_started", "run_dir": str(self.run_dir)})  # 把本次数据目录显示到界面。
            self.log(f"启动 {'双通道' if len(self.configs) == 2 else '单通道'}循环，共 {self.configs[0].cycles} 组。")  # 记录模式和总组数。
            self.check_abort()  # 连接设备前再次响应停止按钮。
            with self.io_lock:  # 连接和检查通道时只允许这一段访问控制器。
                self._open_channels()  # 执行上一节展示的连接、旧保持清理和闭环设置。
            self.check_abort()  # 通道准备完成后再次响应停止按钮。
            # 先确认所有数据文件都能创建；保存目录不可写时绝不开始移动。
            for config in self.configs:  # 在位移台开始移动前，为每个通道先准备好数据文件。
                runner = RecordedRunner(config, self, self.backends[config.channel])  # 创建当前通道的循环工作部分。
                self.runners.append(runner)  # 保存它，后面统一启动和等待。
                runner.prepare_files()  # 测试数据文件能否正常创建；失败时不开始移动。
            for runner in self.runners:  # 所有通道文件都准备好后再开始。
                runner.start()  # 单通道启动一个工作部分，双通道启动左右两个。
            for runner in self.runners:  # 等待每个通道完成或因错误停止。
                runner.join()  # 等待期间界面仍由另一个线程更新，不会卡死。
            if self.cancel.is_set():  # 用户停止或任一通道报错时会设置这个标记。
                status, final_message = self.cancel_kind, self.cancel_reason  # 使用真实停止种类和原因，不假装完成。
        except (UserAbort, EmergencyStop) as exc:  # 捕获已经说明原因的普通停止或紧急停止。
            status = self.cancel_kind or "已停止"  # 使用当前停止状态；没有时使用“已停止”。
            final_message = str(exc)  # 保存容易看懂的停止原因。
        except Exception as exc:  # 处理连接、文件或其他没有预料到的错误。
            status, final_message = "异常停止", str(exc)  # 最终状态明确标成异常。
            self.cancel_run(status, final_message)  # 通知所有通道立即硬停止。
            try:  # 尽量把详细错误写入日志。
                self.log(traceback.format_exc())  # 保存详细信息，方便以后排查。
            except Exception:  # 即使日志目录本身有问题，也必须继续执行设备停止。
                pass  # 不让第二个保存错误盖过硬件停止清理。
        finally:  # 无论正常完成、用户停止还是报错都一定执行下面的清理。
            for runner in self.runners:  # 先确认所有通道工作部分已经退出。
                if runner.is_alive():  # 只等待仍在运行的通道。
                    runner.join()  # 等到它响应停止标记并保存当前组数据。
            # 运行结束前关闭持续保持；异常或紧急停止时明确使用硬停止。
            self.stop_all(emergency=status not in ("完成", "已停止"))  # 正常结束用普通停止，严重错误用厂家规定的双 Stop。
            for stopper in self.stop_threads:  # 等待点击按钮时启动的所有停止线程。
                stopper.join()  # 确保停止动作和状态确认都已经结束。
            if self.stop_failures:  # 任何通道没有真正停住或保持没有解除，都不能显示完成。
                status = "异常停止"  # 把最终状态强制改成异常。
                final_message = "；".join(self.stop_failures) + "；请检查控制器状态，必要时断开设备电源。"  # 汇总所有失败通道并给出处理建议。
            with self.io_lock:  # 关闭控制器连接时不允许其他线程同时访问它。
                if self.device_handle is not None:  # 真实单/双通道共用一个设备连接时进入这里。
                    try:  # 尝试关闭厂家控制器连接。
                        self.owner.ctl.Close(self.device_handle)  # 释放本次打开的真实设备连接。
                    except Exception as exc:  # 关闭连接失败也不能显示正常完成。
                        status, final_message = "异常停止", f"关闭设备失败：{exc}"  # 记录失败原因。
                    self.device_handle = None  # 无论厂家关闭结果如何，都不再把旧连接当成可用。
                else:  # 演示模式或分别打开通道的情况进入这里。
                    for backend in self.backends.values():  # 逐个关闭已经建立的通道部分。
                        try:  # 某个通道关闭失败时仍继续关闭其他通道。
                            backend.raw.close()  # 关闭当前通道。
                        except Exception:  # 演示或清理阶段的关闭错误只在这里忽略。
                            pass  # 继续处理剩余通道和保存最终结果。
            for runner in self.runners:  # 硬件停止后关闭所有通道的数据文件。
                runner.close_files()  # 把已经写入的数据刷新到 U 盘。
            try:  # 最后关闭公共事件表并写最终摘要。
                if self.group_events:  # 只有成功创建过事件表时才关闭。
                    self.group_events.close()  # 刷新并关闭每组事件表。
                self._write_summary(status, final_message)  # 保存最终状态、参数和停止原因。
                self.log(f"{status}：{final_message}")  # 在运行日志最后写明结果。
            except Exception as exc:  # 最终文件保存失败时进入这里。
                status, final_message = "保存失败", f"保存最终记录失败：{exc}；{final_message}"  # 保留原结果并补充保存失败原因。
            self.events.put({"type": "session_done", "status": status, "message": final_message,  # 把最终状态和说明送到界面。
                             "run_dir": str(self.run_dir or ""), "results": self.results})  # 同时告诉界面数据目录和各通道结果。


class OneTimeOriginExplanation:  # 这一段负责阻止同一次任务重复设零。
    def zero(self) -> None:  # 这个函数只允许在点击“开始”后的准备阶段调用一次。
        # 这个保护会阻止后续循环再次设零，避免把小回程误差变成新的起点。
        with self.session.io_lock:  # 单通道或双通道都排队访问控制器，避免两个命令同时发出。
            self.session.check_abort()  # 如果用户已经按了停止，就不要再改变坐标。
            if self.origin_established:  # 检查本次任务是否已经建立过固定起点。
                raise RuntimeError("本次任务的固定起点已经建立，程序已阻止再次设零。")  # 第二次调用直接报错，防止旧问题重新出现。
            before = self.raw.get_position_um()  # 读取设零前控制器显示的旧坐标，只用于保存记录。
            self.raw.zero()  # 把当前物理位置命名为本次任务的 0；这一步不会让台子移动。
            self.origin_source_position_um = before  # 保存旧坐标，方便以后核对从什么坐标建立了起点。
            self.origin_established = True  # 记住已经设过一次，后面任何重复设零都会被拦住。
            self.offset = 0.0  # 固定起点版不再累计每组设零量，保留 0 是为了让以前的数据表还能照常保存。


class FixedCycleExplanation:  # 这一段是每一组真正的运动顺序。
    def _run_one_cycle(self, cycle: int) -> None:  # cycle 是当前第几组。
        # x 是从固定起点向任意一侧移动的距离。
        x = abs(self.config.x_um)  # 这里再次取绝对值作保护；界面输入负数会在运行前被拒绝。
        # 先去正端点，停留后回到整次任务唯一的固定起点。
        self._move_to(cycle, x, self.config.move_velocity_um_s, "正向到 +x")  # 从固定起点移动到正端点。
        self._hold(cycle, x, self.config.dwell_s, "正向停留")  # 在正端点等待用户填写的时间，同时检查位置有没有超差。
        self._move_to(cycle, 0.0, self.config.return_velocity_um_s, "正向返回固定起点")  # 命令位移台回到本次任务唯一的 0。
        self._record_return_position(cycle, "正向")  # 读取并保存正向回程结果；只记录，不重新设零。
        self._wait_interruptible(self.config.positive_negative_delay_s, cycle, "正反向间隔", target_um=0.0)  # 换方向前等待，并继续检查是否守在固定起点。

        # 再去负端点，停留后仍回到同一个固定起点；这里不再重新设零。
        self._move_to(cycle, -x, self.config.move_velocity_um_s, "反向到 -x")  # 从同一个固定起点移动到负端点。
        self._hold(cycle, -x, self.config.dwell_s, "反向停留")  # 在负端点等待并检查位置误差。
        self._move_to(cycle, 0.0, self.config.return_velocity_um_s, "反向返回固定起点")  # 再回到最初建立的固定起点。
        self._record_return_position(cycle, "反向")  # 保存本组最终位置；仍然只记录，不重新设零。

    def _establish_fixed_origin(self) -> None:  # 整次任务开始前调用一次，所有组共用这个起点。
        # 读取原来的控制器坐标，只用于日志；这个数不是第二个传感器的读数。
        self._check_abort()  # 用户已经要求停止时，不再建立起点。
        before_um = self._backend().get_position_um()  # 读取同一个通道的位置反馈，记下设零前显示的数。
        self.origin_source_position_um = before_um  # 将旧坐标保存到结果文件，便于事后核对。
        self._log(f"建立本次固定起点：设零前控制器坐标 {before_um:.6f} μm")  # 在日志里告诉用户设零前是多少。

        # 只在整次任务开始时把当前位置命名为 0；这里不让位移台发生移动。
        self._backend().zero()  # 调用上一段只能成功一次的设零函数。
        self.prev_sample_t = None  # 清除设零前的读数时间，避免把数字跳到 0 误算成高速移动。
        self.prev_sample_pos = None  # 清除设零前的位置，下一次速度从头计算。
        self.prev_velocity_um_s = 0.0  # 设零不是物理移动，所以速度重新从 0 开始记录。
        time.sleep(min(0.10, max(0.0, self.config.settle_s)))  # 最多等 0.1 秒，让控制器完成坐标更新。
        sample = self._sample(0, "固定起点已建立", target_um=0.0, note="整次任务只设零这一次")  # 读回设零后的真实位置并保存。
        self._common_safety(sample, target_um=0.0)  # 检查控制器是否报告故障、速度或位置异常。
        if self.config.final_error_um > 0 and abs(sample.position_um) > self.config.final_error_um:  # 设零后读数仍离 0 太远时不能开始运动。
            raise EmergencyStop(  # 停止启动流程，避免带着错误起点继续。
                f"固定起点设置失败：设零后读数为 {sample.position_um:.6g} μm，超过允许偏差 "  # 告诉用户实际读数。
                f"{self.config.final_error_um:.6g} μm"  # 告诉用户允许相差多少。
            )
        self._log("固定起点建立完成；后续所有组都回到这个起点，不再重新设零。")  # 日志确认固定起点已经生效。

    def _move_to(self, cycle: int, target_um: float, velocity_um_s: float, phase: str) -> None:  # 发出一段移动，并持续读取位置直到确认到位。
        self._check_abort()  # 每段移动前先看用户或另一个通道是否已经要求停止。
        if velocity_um_s <= 0:  # 速度为 0 或负数无法正常移动。
            raise ValueError(f"{phase}: 速度必须大于 0")  # 在发命令前告诉用户参数错误。
        # 在发送命令前先检查目标，防止错误参数让位移台越过固定起点两侧的安全范围。
        if self.config.max_abs_position_um > 0 and abs(target_um) > self.config.max_abs_position_um:  # 比较目标与允许的最远距离。
            raise EmergencyStop(  # 目标超范围时不发送任何移动命令。
                f"{phase}: 目标 {target_um:.6g} μm 超过离固定起点最远允许距离 "  # 显示准备前往的目标。
                f"±{self.config.max_abs_position_um:.6g} μm"  # 显示用户设置的安全范围。
            )

        start_pos = self._backend().get_position_um()  # 读取这一段开始时的实际反馈位置。
        distance_um = abs(target_um - start_pos)  # 计算还需要移动多远。
        self._log(  # 把目标、速度和起点写入日志。
            f"循环 {cycle}: {phase}, target={target_um:.6g} um, "  # 日志前半段：组号、阶段和目标。
            f"v={velocity_um_s:.6g} um/s, start={start_pos:.6g} um"  # 日志后半段：速度和实际起点。
        )
        self._backend().move_abs(target_um, velocity_um_s, self.config.acceleration_um_s2)  # 向控制器发送带位置反馈的移动命令。

        start_t = time.monotonic()  # 记下这段移动开始的时间，用来判断是否超时。
        timeout_s = self._move_timeout(distance_um, velocity_um_s)  # 根据距离和速度计算最长允许时间。
        last_progress_t = start_t  # 初始时把开始时间当成最近一次发生明显移动的时间。
        last_progress_pos = start_pos  # 初始时把起点当成判断“有没有继续动”的参考位置。
        movement_seen = False  # 先记为还没读到控制器报告“正在移动”。

        while True:  # 循环读取位置，直到确认到位或发现错误。
            self._sleep_sample()  # 等到下一次位置读取时间，同时响应停止按钮。
            sample = self._sample(cycle, phase, target_um=target_um)  # 读取并保存位置、速度和控制器状态。
            self._common_safety(sample, target_um=target_um)  # 任何故障、范围超限或速度超限都会立即停止。

            state = sample.state  # 取出刚读到的控制器状态。
            moving = self._backend().is_moving(state)  # 判断控制器此刻是否报告“正在移动”。
            movement_seen = movement_seen or moving  # 只要本段曾经报告移动，就一直记住。
            elapsed = time.monotonic() - start_t  # 计算本段已经用了多少秒。

            if abs(sample.position_um - last_progress_pos) >= self.config.min_progress_um:  # 位置变化达到自动设定的最小判断量，说明仍在前进。
                last_progress_pos = sample.position_um  # 把当前位置作为下一次判断的参考。
                last_progress_t = time.monotonic()  # 从现在重新计算“多久没明显移动”。

            if self.config.stuck_timeout_s > 0 and distance_um > max(self.config.final_error_um, self.config.min_progress_um) * 2:  # 移动距离足够大时才启用卡住判断。
                no_progress_s = time.monotonic() - last_progress_t  # 算出已经多久没有明显位置变化。
                if moving and elapsed > 0.5 and no_progress_s >= self.config.stuck_timeout_s:  # 控制器仍说在动，但长时间几乎没动。
                    raise EmergencyStop(  # 判定可能卡住，停止运行。
                        f"{phase}: 可能卡住，{no_progress_s:.2f}s 内位置变化小于 "  # 显示持续时间。
                        f"{self.config.min_progress_um:g} um"  # 显示用于判断的最小变化量；它不是运动步长。
                    )

            if elapsed > timeout_s:  # 本段运动超过自动计算的最长时间。
                raise EmergencyStop(f"{phase}: 超过单段最大运动时间 {timeout_s:.2f}s")  # 停止并说明超时多久。

            # 很短的移动可能在第一次读取前就完成；此时只要已经进入允许范围，也可以开始到位确认。
            within_allowed_error = (  # 计算当前位置是否已经进入用户允许的目标范围。
                self.config.final_error_um <= 0  # 为了不影响以前的设置保留这个判断；新版界面已禁止填 0 关闭保护。
                or abs(sample.position_um - target_um) <= self.config.final_error_um  # 实际位置与目标之差没有超过允许值。
            )
            can_finish = movement_seen or elapsed >= 0.30 or within_allowed_error  # 防止命令刚发出就因状态来不及变化而误判完成。
            if can_finish and not moving:  # 控制器不再报告移动后，进入连续到位确认。
                # 控制器不再报告移动后，还要连续观察一小段时间，不能只凭一次读数就判定到位。
                self._confirm_stable_arrival(cycle, target_um, phase)  # 连续检查默认 0.2 秒。
                return  # 连续检查通过，这一段移动才算真正完成。

    def _confirm_stable_arrival(self, cycle: int, target_um: float, phase: str) -> None:  # 连续确认位置稳定，而不是只看一次读数。
        # settle_s 默认是 0.2 秒；设成 0 时仍至少读取一次最终位置。
        end_t = time.monotonic() + max(0.0, self.config.settle_s)  # 计算连续观察到什么时候结束。
        checked_once = False  # 确保观察时间为 0 时也至少读取一次。
        while not checked_once or time.monotonic() < end_t:  # 至少执行一次，并持续到观察时间结束。
            self._sleep_sample()  # 等待下一次位置读数。
            sample = self._sample(cycle, phase + " 到位确认", target_um=target_um)  # 读取实际反馈位置并保存。
            self._common_safety(sample, target_um=target_um)  # 检查控制器错误、位置范围和速度保护。
            checked_once = True  # 已经完成至少一次到位检查。
            if self._backend().is_moving(sample.state):  # 到位确认期间又出现正在移动状态时不接受这次结果。
                raise EmergencyStop(f"{phase}: 到位确认期间控制器又报告正在移动")  # 停止并告诉用户原因。
            final_error = abs(sample.position_um - target_um)  # 计算反馈位置与目标相差多少。
            if self.config.final_error_um > 0 and final_error > self.config.final_error_um:  # 任何一次读数超过允许值都不算稳定到位。
                raise EmergencyStop(  # 停止并把实际误差和允许误差都写清楚。
                    f"{phase}: 当前位置与目标相差 {final_error:.6g} μm，超过允许值 "  # 显示当前误差。
                    f"{self.config.final_error_um:.6g} μm"  # 显示用户填写的允许值。
                )

    def _check_stationary_error(self, sample: PositionSample, target_um: Optional[float]) -> None:  # 端点停留、组间等待和双通道互等时使用同一项位置检查。
        # 只有等待或停留时才调用这里；移动途中离目标很远属于正常现象。
        if target_um is None or self.config.hold_error_um <= 0:  # 没有目标时跳过；新版界面已禁止把允许误差填成 0。
            return
        error = abs(sample.position_um - target_um)  # 计算等待时当前位置离应该保持的位置多远。
        if error > self.config.hold_error_um:  # 超过允许相差时停止，不能继续积累偏移。
            raise EmergencyStop(  # 生成容易看懂的停止原因。
                f"{sample.phase}: 当前位置离应保持的位置相差 {error:.6g} μm，超过允许值 "  # 显示实际偏差和发生阶段。
                f"{self.config.hold_error_um:.6g} μm"  # 显示允许偏差。
            )


class ReturnRecordExplanation:  # 这一段保存每次回到固定起点后的读数。
    def _record_return_position(self, cycle: int, direction: str) -> None:  # direction 是“正向”或“反向”。
        # 回程完成后再读一次位置；这里只记录，不再把当前位置重新设为零。
        sample = self._sample(cycle, f"{direction}回到固定起点后记录", 0.0,  # 读取相对固定起点的位置，目标仍是 0。
                              "固定起点版：记录回程位置，不重新设零")  # 在数据里明确标注本次没有改变零点。
        self._common_safety(sample, 0.0)  # 检查控制器故障、位置范围和速度。
        self._check_stationary_error(sample, 0.0)  # 检查回程位置是否仍在用户允许的误差内。
        if self.group_row is not None:  # 本组记录已经建立时才填写汇总数据。
            if direction == "正向":  # 正向端点回程完成。
                self.group_row["positive_return_position_um"] = sample.position_um  # 保存正向回到固定起点后的反馈位置。
            if direction == "反向":  # 反向端点回程完成，也就是本组运动完成。
                self.group_row["negative_return_position_um"] = sample.position_um  # 保存反向回程位置。
                self.group_row["end_controller_position_um"] = sample.position_um  # 保存本组结束时控制器的相对位置读数。
                self.group_row["end_position_um"] = sample.position_um  # 保存界面显示的本组结束位置；固定起点版中与上一项相同。
                self.group_row["displacement_um"] = self.group_row["end_position_um"] - self.group_row["start_position_um"]  # 计算本组结束减开始的净偏移。
                self.session.record_event("循环后位置", self.group_row)  # 立即写入数据文件并更新界面。
        self._log(f"第 {cycle} 组{direction}回程位置 {sample.position_um:.6f} μm（相对本次固定起点）")  # 日志留下人能直接读懂的回程位置。


class SimpleInputExplanation:  # 这一段说明界面怎样把少量输入变成完整运行参数。
    def _read_configs(self):  # 用户点击“开始循环”后读取界面参数。
        try:  # 先读取两个整数和一个小数形式的公共参数。
            cycles = int(self.total.get().strip())  # 读取循环总组数。
            every = int(self.save_every.get().strip())  # 读取每隔几组额外生成图表。
            sample_interval = float(self.sample_interval.get().strip())  # 读取位置记录间隔。
        except ValueError as exc:  # 用户填了文字或不符合数字格式时来到这里。
            raise ValueError("循环总组数、每隔几组生成图表需填写整数；位置记录间隔需填写数字。") from exc  # 用中文指出正确格式。
        configs = []  # 准备保存单通道或双通道的最终参数。
        for fields in self.channel_fields[:2 if self.mode.get() == "双通道" else 1]:  # 单通道读取左侧一组，双通道读取左右两组。
            values = {}  # 暂存当前通道在主界面填写的数字。
            for key, label, _ in self.BASIC_MOTION_FIELDS:  # 逐项读取移动距离、速度、等待和保护值。
                try:  # 把输入框中的文字转成数字。
                    values[key] = float(fields[key].get().strip())  # 保存当前输入项的数值。
                except ValueError as exc:  # 某一项不是数字时来到这里。
                    raise ValueError(f"{label} 必须填写数字。") from exc  # 直接告诉用户是哪一项填错了。
            try:  # 通道号必须单独按整数读取。
                channel = int(fields["channel"].get().strip())  # 例如 0 或 1。
            except ValueError as exc:  # 通道号不是整数时来到这里。
                raise ValueError("通道号必须填写整数。") from exc  # 阻止错误通道号进入控制器。
            # 用户只填一个移动速度；回到起点时自动使用相同速度。
            values["return_velocity_um_s"] = values["move_velocity_um_s"]  # 不再要求用户理解和填写第二个速度。
            # 下面这些参数使用程序预设的自动值，避免用户必须理解并填写大量专业参数。
            values.update(acceleration_um_s2=500.0, settle_s=0.20,  # 自动使用 500 μm/s² 加速度，并连续观察到位位置 0.2 秒。
                          hold_error_um=values["final_error_um"], max_move_time_s=0.0,  # 等待时使用同一个允许偏差，移动最长时间自动计算。
                          stuck_timeout_s=5.0, min_progress_um=0.02, continuous_hold=True)  # 连续 5 秒几乎不动就停止，并自动开启到位后持续保持。
            configs.append(MotionConfig(**values, channel=channel, locator=self.locator.get().strip(),  # 组合当前通道的移动参数、通道号和设备地址。
                simulate=self.simulate.get(), cycles=cycles, sample_interval_s=sample_interval,  # 加入演示模式选择、总组数和位置记录间隔。
                output_dir=self.output_dir.get().strip() or str(base_directory() / "MCS2_cycle_runs"),  # 使用用户选择的保存目录；空白时使用软件旁边的默认目录。
                save_mode=self.SAVE_MODES[self.save_mode.get()], save_every_cycles=every))  # 加入额外单组文件的保存方式。
        validate_configs(configs)  # 在连接设备前统一检查范围、速度、通道号和数字是否合理。
        return configs  # 把检查通过的参数交给运行部分。


if __name__ == "__main__":  # 只有用户直接运行这份说明文件时进入这里。
    print("这是逐行中文注释版代码，只用于阅读，不会连接或移动位移台。")  # 明确告诉用户这份文件不会操作设备。

