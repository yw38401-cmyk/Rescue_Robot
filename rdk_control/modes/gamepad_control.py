#!/usr/bin/env python3
"""RDK本地Linux手柄遥控；只发送语义命令，不打开USB CDC或UART4。"""

from __future__ import annotations

import argparse
import errno
import glob
import os
from pathlib import Path
import select
import struct
import time
from typing import Any

from gateway_client import GatewayClient


JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
JS_EVENT_STRUCT = struct.Struct("IhBB")

SEND_PERIOD_S = 0.02
TELEMETRY_TIMEOUT_S = 0.50
FORWARD_LIMIT_MM_S = 3000
REVERSE_LIMIT_MM_S = 800
ANGULAR_LIMIT_DDEG_S = 600
FORWARD_TURN_MAX_MM_S = 300
BOX_SERVO_MIN_DDEG = 1050
BOX_SERVO_CENTER_DDEG = 1350
BOX_SERVO_MAX_DDEG = 1620
BOX_SERVO_STEP_DDEG = 50
BOX_SERVO_RATE_DDEG_S = 100


def apply_deadzone(value: float, deadzone: float) -> float:
    """去除摇杆中心漂移，并把死区外剩余行程重新映射到0～1。"""
    magnitude = abs(value)
    if magnitude <= deadzone:
        return 0.0
    scaled = (magnitude - deadzone) / (1.0 - deadzone)
    return scaled if value > 0.0 else -scaled


def normalize_trigger(value: float, released_value: float = -1.0) -> float:
    """把Xbox LT从驱动给出的释放基线映射为0、完全压下映射为1。"""
    released = max(-1.0, min(0.9, released_value))
    normalized = (value - released) / (1.0 - released)
    return max(0.0, min(1.0, normalized))


def map_throttle_half(trigger: float, high_half: bool) -> float:
    """用完整扳机行程细分0～50%或50～100%线性速度区间。"""
    trigger = max(0.0, min(1.0, trigger))
    if trigger <= 0.02:
        return 0.0
    if high_half:
        return 0.50 + trigger * 0.50
    return trigger * 0.50


def compute_gamepad_command(
        steering_axis: float, forward_trigger: float,
        reverse_trigger: float, deadman_pressed: bool,
        forward_speed_mm_s: int, reverse_speed_mm_s: int,
        angular_speed_ddeg_s: int, deadzone: float = 0.15,
        invert_steering: bool = False,
        ) -> tuple[int, int, bool]:
    """把左摇杆转换为与电脑WASD相同的车体线/角速度语义。"""
    if not deadman_pressed:
        return 0, 0, False

    steering = apply_deadzone(steering_axis, deadzone)
    if invert_steering:
        steering = -steering

    forward_throttle = max(0.0, min(1.0, forward_trigger))
    reverse_throttle = max(0.0, min(1.0, reverse_trigger))
    trigger_deadzone = 0.02
    forward_active = forward_throttle > trigger_deadzone
    reverse_active = reverse_throttle > trigger_deadzone
    if forward_active == reverse_active:
        # 两个扳机同时压下是方向冲突；两个都松开也是普通停车。
        # 正式V1拒绝原地旋转；只推横轴必须保持停车。
        return 0, 0, False

    forward_speed = max(0, min(forward_speed_mm_s, FORWARD_LIMIT_MM_S))
    reverse_speed = max(0, min(reverse_speed_mm_s, REVERSE_LIMIT_MM_S))
    angular_speed = max(0, min(angular_speed_ddeg_s, ANGULAR_LIMIT_DDEG_S))

    if forward_active:
        turn_limit = min(forward_speed, FORWARD_TURN_MAX_MM_S)
        linear_limit = round(
            forward_speed - abs(steering) * (forward_speed - turn_limit))
        linear = round(forward_throttle * linear_limit)
    else:
        linear = -round(reverse_throttle * reverse_speed)

    # 横轴向左通常为负；协议规定左转角速度为正。
    angular = round(-steering * angular_speed)
    return linear, angular, True


def parse_spd4(line: str) -> dict[str, str]:
    if not line.startswith("SPD4,"):
        return {}
    result: dict[str, str] = {}
    for item in line.split(",")[1:]:
        if "=" in item:
            key, value = item.split("=", 1)
            result[key] = value
    return result


def remote_status_ready(fields: dict[str, str]) -> bool:
    return (fields.get("state") == "5" and
            fields.get("link") == "1" and
            fields.get("lfault") == "0")


class LinuxJoystick:
    """读取旧而稳定的Linux joydev 8字节事件接口。"""

    def __init__(self, device: Path) -> None:
        self.device = device
        self.file_descriptor: int | None = None
        self.axes: dict[int, float] = {}
        self.buttons: dict[int, bool] = {}

    def open(self) -> None:
        self.file_descriptor = os.open(
            self.device, os.O_RDONLY | os.O_NONBLOCK)

    def close(self) -> None:
        if self.file_descriptor is not None:
            os.close(self.file_descriptor)
            self.file_descriptor = None

    def read_events(self, timeout_s: float) -> list[tuple[str, int, float | bool, bool]]:
        if self.file_descriptor is None:
            raise RuntimeError("joystick is not open")
        readable, _, exceptional = select.select(
            [self.file_descriptor], [], [self.file_descriptor], timeout_s)
        if exceptional:
            raise ConnectionError(f"手柄设备异常：{self.device}")
        if not readable:
            return []

        events: list[tuple[str, int, float | bool, bool]] = []
        while True:
            try:
                data = os.read(self.file_descriptor, JS_EVENT_STRUCT.size)
            except BlockingIOError:
                break
            except OSError as error:
                if error.errno in (errno.ENODEV, errno.EIO):
                    raise ConnectionError(f"手柄已断开：{self.device}") from error
                raise
            if not data:
                raise ConnectionError(f"手柄已断开：{self.device}")
            if len(data) != JS_EVENT_STRUCT.size:
                raise ConnectionError("收到不完整的Linux手柄事件")

            _milliseconds, raw_value, raw_type, number = \
                JS_EVENT_STRUCT.unpack(data)
            is_initial = bool(raw_type & JS_EVENT_INIT)
            event_type = raw_type & ~JS_EVENT_INIT
            if event_type == JS_EVENT_AXIS:
                value = max(-1.0, min(1.0, raw_value / 32767.0))
                self.axes[number] = value
                events.append(("axis", number, value, is_initial))
            elif event_type == JS_EVENT_BUTTON:
                pressed = raw_value != 0
                self.buttons[number] = pressed
                events.append(("button", number, pressed, is_initial))
        return events

    def axis(self, number: int) -> float:
        return self.axes.get(number, 0.0)

    def button(self, number: int) -> bool:
        return self.buttons.get(number, False)


class DeadmanArmer:
    """禁止在程序启动时按键已压住的情况下直接动车。"""

    def __init__(self) -> None:
        self.release_seen = False

    def update(self, pressed: bool) -> bool:
        if not pressed:
            self.release_seen = True
            return False
        return self.release_seen


class SpeedHalfToggle:
    """LB只在停车时按下沿切换低半段/高半段速度。"""

    def __init__(self) -> None:
        self.high_half = False
        self.button_was_pressed = False

    def update(self, button_pressed: bool, triggers_released: bool) -> bool:
        changed = False
        rising_edge = button_pressed and not self.button_was_pressed
        if rising_edge and triggers_released:
            self.high_half = not self.high_half
            changed = True
        self.button_was_pressed = button_pressed
        return changed


class BoxServoDpadControl:
    """十字键纵轴按下沿控制PC0方框舵机，每次只移动5度。"""

    def __init__(self) -> None:
        self.target_ddeg = BOX_SERVO_CENTER_DDEG
        self.previous_direction = 0
        self.neutral_seen = False
        self.enabled = False
        self.reset_was_pressed = False
        self.reset_release_seen = False

    def update(self, dpad_y: float, allow_motion: bool,
               reset_pressed: bool = False) -> int | None:
        if dpad_y <= -0.50:
            direction = -1
        elif dpad_y >= 0.50:
            direction = 1
        else:
            direction = 0

        if direction == 0:
            self.neutral_seen = True
        if not reset_pressed:
            self.reset_release_seen = True

        target: int | None = None
        pressed_edge = direction != 0 and self.previous_direction == 0
        reset_pressed_edge = (
            reset_pressed and not self.reset_was_pressed and
            self.reset_release_seen)
        if allow_motion and reset_pressed_edge:
            self.target_ddeg = BOX_SERVO_CENTER_DDEG
            self.enabled = True
            target = self.target_ddeg
        elif allow_motion and self.neutral_seen and pressed_edge:
            # 左侧观察：程序角度减小=顺时针，角度增加=反方向。
            next_target = self.target_ddeg + direction * BOX_SERVO_STEP_DDEG
            self.target_ddeg = max(
                BOX_SERVO_MIN_DDEG,
                min(BOX_SERVO_MAX_DDEG, next_target))
            self.enabled = True
            target = self.target_ddeg

        self.previous_direction = direction
        self.reset_was_pressed = reset_pressed
        return target

    def request_disable(self) -> bool:
        if not self.enabled:
            return False
        self.enabled = False
        return True


def discover_device(requested: Path | None) -> Path:
    if requested is not None:
        if not requested.exists():
            raise FileNotFoundError(f"手柄设备不存在：{requested}")
        return requested
    candidates = sorted(Path(path) for path in glob.glob("/dev/input/js*"))
    if not candidates:
        raise FileNotFoundError(
            "没有发现/dev/input/js*；检查手柄连接和内核joydev模块")
    if len(candidates) > 1:
        joined = ", ".join(str(path) for path in candidates)
        raise RuntimeError(
            f"发现多个手柄：{joined}；请用RESCUE_GAMEPAD_DEVICE明确选择")
    return candidates[0]


def diagnose(device: Path, duration_s: float) -> int:
    joystick = LinuxJoystick(device)
    joystick.open()
    last_printed_axes: dict[int, float] = {}
    print(f"诊断设备：{device}", flush=True)
    print("依次推左摇杆横轴、纵轴，再按住计划作为死手键的按钮。", flush=True)
    print("只读取事件，不连接网关，也不会驱动车轮。", flush=True)
    deadline = time.monotonic() + duration_s
    try:
        while time.monotonic() < deadline:
            for event_type, number, value, is_initial in \
                    joystick.read_events(0.10):
                if is_initial:
                    continue
                if event_type == "axis":
                    axis_value = float(value)
                    previous = last_printed_axes.get(number)
                    changed_enough = previous is None or abs(
                        axis_value - previous) >= 0.10
                    at_endpoint = abs(axis_value) >= 0.98
                    if changed_enough or at_endpoint:
                        print(
                            f"axis {number} = {axis_value:+.3f}", flush=True)
                        last_printed_axes[number] = axis_value
                else:
                    state = "pressed" if bool(value) else "released"
                    print(f"button {number} = {state}", flush=True)
    finally:
        joystick.close()
    return 0


class GamepadRunner:
    def __init__(self, gateway: GatewayClient, joystick: LinuxJoystick,
                 steering_axis: int, left_trigger_axis: int,
                 right_trigger_axis: int, deadman_button: int,
                 speed_toggle_button: int,
                 dpad_y_axis: int,
                 servo_reset_button: int,
                 forward_speed_mm_s: int, reverse_speed_mm_s: int,
                 angular_speed_ddeg_s: int, deadzone: float,
                 invert_steering: bool) -> None:
        self.gateway = gateway
        self.joystick = joystick
        self.steering_axis = steering_axis
        self.left_trigger_axis = left_trigger_axis
        self.right_trigger_axis = right_trigger_axis
        self.deadman_button = deadman_button
        self.speed_toggle_button = speed_toggle_button
        self.dpad_y_axis = dpad_y_axis
        self.servo_reset_button = servo_reset_button
        self.forward_speed_mm_s = forward_speed_mm_s
        self.reverse_speed_mm_s = reverse_speed_mm_s
        self.angular_speed_ddeg_s = angular_speed_ddeg_s
        self.deadzone = deadzone
        self.invert_steering = invert_steering
        self.deadman_armer = DeadmanArmer()
        self.speed_half_toggle = SpeedHalfToggle()
        self.box_servo_control = BoxServoDpadControl()
        self.left_trigger_released = False
        self.right_trigger_released = False
        self.left_trigger_rest = -1.0
        self.right_trigger_rest = -1.0
        self.latest_status_time = 0.0
        self.status_ready = False
        self.next_servo_send = 0.0

    def drain_gateway(self, now: float) -> None:
        for message in self.gateway.receive_available():
            message_type = message.get("type")
            if message_type == "telemetry":
                fields = parse_spd4(str(message.get("line", "")))
                if fields:
                    self.latest_status_time = now
                    self.status_ready = remote_status_ready(fields)
            elif message_type in ("fault", "error"):
                raise RuntimeError(str(message.get("message", "gateway fault")))

    def run(self) -> None:
        self.joystick.open()
        next_send = time.monotonic()
        last_output: tuple[int, int, bool] | None = None
        try:
            while True:
                self.joystick.read_events(0.005)
                now = time.monotonic()
                self.drain_gateway(now)
                if now < next_send:
                    continue

                deadman = self.deadman_armer.update(
                    self.joystick.button(self.deadman_button))
                raw_left_trigger = self.joystick.axis(self.left_trigger_axis)
                if raw_left_trigger <= -0.80:
                    self.left_trigger_released = True
                    self.left_trigger_rest = raw_left_trigger
                raw_right_trigger = self.joystick.axis(self.right_trigger_axis)
                if raw_right_trigger <= -0.80:
                    self.right_trigger_released = True
                    self.right_trigger_rest = raw_right_trigger
                raw_forward_trigger = normalize_trigger(
                    raw_left_trigger, self.left_trigger_rest)
                raw_reverse_trigger = normalize_trigger(
                    raw_right_trigger, self.right_trigger_rest)
                triggers_released = (
                    raw_forward_trigger <= 0.02 and
                    raw_reverse_trigger <= 0.02)
                if self.speed_half_toggle.update(
                        self.joystick.button(self.speed_toggle_button),
                        triggers_released):
                    half_name = "50%-100%" if \
                        self.speed_half_toggle.high_half else "0%-50%"
                    print(f"gamepad speed range={half_name}", flush=True)
                forward_trigger = map_throttle_half(
                    raw_forward_trigger, self.speed_half_toggle.high_half)
                reverse_trigger = map_throttle_half(
                    raw_reverse_trigger, self.speed_half_toggle.high_half)
                if not (self.left_trigger_released and
                        self.right_trigger_released):
                    deadman = False
                output = compute_gamepad_command(
                    self.joystick.axis(self.steering_axis),
                    forward_trigger, reverse_trigger, deadman,
                    self.forward_speed_mm_s, self.reverse_speed_mm_s,
                    self.angular_speed_ddeg_s, self.deadzone,
                    self.invert_steering)
                self.gateway.send_command(*output)

                servo_target = self.box_servo_control.update(
                    self.joystick.axis(self.dpad_y_axis), True,
                    self.joystick.button(self.servo_reset_button))
                if servo_target is not None:
                    self.next_servo_send = 0.0
                    print(
                        f"box servo target={servo_target / 10.0:.1f}deg",
                        flush=True)
                if self.box_servo_control.enabled and \
                        now >= self.next_servo_send:
                    self.gateway.send_actuator(
                        1, 1, self.box_servo_control.target_ddeg,
                        BOX_SERVO_RATE_DDEG_S)
                    self.next_servo_send = now + 0.10
                if output != last_output:
                    print(
                        f"gamepad v={output[0]} mm/s "
                        f"w={output[1] / 10.0:+.1f} deg/s "
                        f"deadman={int(output[2])}", flush=True)
                    last_output = output
                next_send = now + SEND_PERIOD_S
        finally:
            try:
                self.gateway.send_actuator(1, 0, 0, 0)
                self.gateway.cancel()
                self.gateway.send_command(0, 0, False)
            except OSError:
                pass
            self.joystick.close()


def integer_environment(name: str, default: int) -> int:
    value = os.environ.get(name)
    return default if value is None else int(value)


def boolean_environment(name: str, default: bool = False) -> bool:
    value = os.environ.get(name)
    if value is None:
        return default
    normalized = value.strip().lower()
    if normalized not in ("true", "false"):
        raise ValueError(f"{name}只能是true或false")
    return normalized == "true"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="RDK本地Linux手柄遥控")
    parser.add_argument("--gateway", type=Path,
                        default=Path("/run/rescue-robot/control.sock"))
    configured_device = os.environ.get("RESCUE_GAMEPAD_DEVICE")
    parser.add_argument(
        "--device", type=Path,
        default=Path(configured_device) if configured_device else None)
    parser.add_argument("--diagnose", action="store_true")
    parser.add_argument("--diagnose-seconds", type=float, default=20.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    device = discover_device(args.device)
    if args.diagnose:
        return diagnose(device, args.diagnose_seconds)

    # Linux xpad/joydev的Xbox常规映射：LX=0、LT=2、RT=5、LB=4、RB=5。
    # RT轴和RB按键编号相同没有冲突，它们属于两种不同事件类型。
    # 实际驱动若不同，先用gamepad-diagnose读取编号，再由环境变量覆盖。
    deadman_button = integer_environment(
        "RESCUE_GAMEPAD_DEADMAN_BUTTON", 5)
    speed_toggle_button = integer_environment(
        "RESCUE_GAMEPAD_SPEED_TOGGLE_BUTTON", 4)

    steering_axis = integer_environment("RESCUE_GAMEPAD_STEERING_AXIS", 0)
    left_trigger_axis = integer_environment(
        "RESCUE_GAMEPAD_LEFT_TRIGGER_AXIS", 2)
    right_trigger_axis = integer_environment(
        "RESCUE_GAMEPAD_RIGHT_TRIGGER_AXIS", 5)
    dpad_y_axis = integer_environment("RESCUE_GAMEPAD_DPAD_Y_AXIS", 7)
    servo_reset_button = integer_environment(
        "RESCUE_GAMEPAD_SERVO_RESET_BUTTON", 0)
    axes = (steering_axis, left_trigger_axis,
            right_trigger_axis, dpad_y_axis)
    if (len(set(axes)) != 4 or min(axes) < 0 or
            min(deadman_button, speed_toggle_button,
                servo_reset_button) < 0 or
            len({deadman_button, speed_toggle_button,
                 servo_reset_button}) != 3):
        raise SystemExit(
            "手柄LX、LT、RT、十字键Y必须是不同非负轴号，A、LB、RB必须是不同非负按键号")

    forward_speed = integer_environment(
        "RESCUE_GAMEPAD_FORWARD_MAX_MM_S", 300)
    reverse_speed = integer_environment(
        "RESCUE_GAMEPAD_REVERSE_MAX_MM_S", 300)
    angular_speed = integer_environment(
        "RESCUE_GAMEPAD_ANGULAR_MAX_DDEG_S", 600)
    deadzone = float(os.environ.get("RESCUE_GAMEPAD_DEADZONE", "0.15"))
    if not 0.05 <= deadzone <= 0.50:
        raise SystemExit("RESCUE_GAMEPAD_DEADZONE必须在0.05到0.50之间")

    joystick = LinuxJoystick(device)
    gateway = GatewayClient("gamepad", args.gateway)
    gateway.connect()
    print(
        f"gamepad mode device={device} LX={steering_axis} "
        f"LT={left_trigger_axis} RT={right_trigger_axis} "
        f"DPAD_Y={dpad_y_axis} A={servo_reset_button} "
        f"LB={speed_toggle_button} RB={deadman_button} "
        f"forward_max={forward_speed} reverse_max={reverse_speed} "
        f"angular_max={angular_speed / 10.0:.1f}deg/s", flush=True)
    try:
        GamepadRunner(
            gateway, joystick, steering_axis, left_trigger_axis,
            right_trigger_axis, deadman_button, speed_toggle_button,
            dpad_y_axis,
            servo_reset_button,
            forward_speed, reverse_speed, angular_speed, deadzone,
            boolean_environment("RESCUE_GAMEPAD_INVERT_STEERING")).run()
    finally:
        gateway.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
