#!/usr/bin/env python3
"""救援机器人Windows遥控UI（标准库Tkinter，无第三方依赖）。"""

from __future__ import annotations

import argparse
import json
import queue
import select
import socket
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
from typing import Any


SEND_PERIOD_S = 0.02
SOCKET_IO_TIMEOUT_S = 1.0
SOCKET_LOOP_SLEEP_S = 0.005
KEY_RELEASE_DEBOUNCE_MS = 50
FORWARD_STANDARD_MM_S = 300
FORWARD_MAX_MM_S = 3000
MEASURED_TURN_DDEG_S = 600
FORWARD_TURN_MAX_MM_S = 300
REVERSE_MAX_MM_S = 800
REVERSE_STANDARD_MM_S = 300
SERVO_CENTER_DEG = 135
SERVO_MIN_DEG = 105
SERVO_MAX_DEG = 162
SERVO_MAX_RATE_DEG_S = 60


def toggle_forward_speed(current_speed_mm_s: int) -> int:
    """兼容旧调用；正式V1允许直行目标逐级提高到全输出区。"""
    return min(current_speed_mm_s, FORWARD_MAX_MM_S)


def compute_drive_command(keys: set[str], speed_mm_s: int,
                          turn_ddeg_s: int,
                          reverse_speed_mm_s: int = REVERSE_STANDARD_MM_S
                          ) -> tuple[int, int, bool]:
    forward = "w" in keys and "s" not in keys
    reverse = "s" in keys and "w" not in keys
    if "w" in keys and "s" in keys:
        return 0, 0, False
    left = "a" in keys and "d" not in keys
    right = "d" in keys and "a" not in keys
    steering = left or right
    if not forward and not reverse and not steering:
        return 0, 0, False
    if reverse:
        reverse_speed = max(0, min(reverse_speed_mm_s, REVERSE_MAX_MM_S))
        linear = -reverse_speed
    elif steering:
        # 紧凑前进转向复用Mode116/117实测入口。直线滑条即使拉到
        # 高速区，也不能通过R=v/omega把转弯半径无意放大。
        linear = min(speed_mm_s, FORWARD_TURN_MAX_MM_S)
    else:
        linear = speed_mm_s
    turn_limit = max(0, min(MEASURED_TURN_DDEG_S, abs(turn_ddeg_s)))
    angular = turn_limit if left else (-turn_limit if right else 0)
    return linear, angular, True


def parse_spd4(line: str) -> dict[str, str]:
    if not line.startswith("SPD4"):
        return {}
    result: dict[str, str] = {}
    # STM32正式遥测以逗号分隔；同时兼容测试脚本的空格分隔写法。
    for token in line.replace(",", " ").split()[1:]:
        if "=" in token:
            key, value = token.split("=", 1)
            result[key] = value
    return result


class RemoteClient(threading.Thread):
    def __init__(self, host: str, port: int, token: str,
                 events: queue.Queue[dict[str, Any]]) -> None:
        super().__init__(daemon=True)
        self.host = host
        self.port = port
        self.token = token
        self.events = events
        self.stop_event = threading.Event()
        self.state_lock = threading.Lock()
        self.command = (0, 0, False)
        self.sequence = 0
        self.pending_estop = False
        self.release_requested = False
        self.pending_actuators: list[tuple[int, int, int, int]] = []
        self.latest_telemetry = ""

    def set_command(self, linear: int, angular: int, deadman: bool) -> None:
        with self.state_lock:
            self.command = (linear, angular, deadman)

    def estop(self) -> None:
        with self.state_lock:
            self.command = (0, 0, False)
            self.pending_estop = True

    def release(self) -> None:
        with self.state_lock:
            self.command = (0, 0, False)
            self.release_requested = True

    def set_actuator(self, actuator_id: int, control_mode: int,
                     target_ddeg: int, maximum_rate_ddeg_s: int) -> None:
        with self.state_lock:
            self.pending_actuators.append((
                actuator_id, control_mode, target_ddeg,
                maximum_rate_ddeg_s))

    def next_sequence(self) -> int:
        self.sequence += 1
        return self.sequence

    def get_latest_telemetry(self) -> str:
        with self.state_lock:
            return self.latest_telemetry

    @staticmethod
    def send_json(sock: socket.socket, message: dict[str, Any]) -> None:
        sock.sendall((json.dumps(message, ensure_ascii=False,
                                 separators=(",", ":")) + "\n").encode("utf-8"))

    def run(self) -> None:
        try:
            with socket.create_connection((self.host, self.port), timeout=3) as sock:
                # 发送允许现场Wi-Fi出现数百毫秒抖动；接收使用select轮询，
                # 因而不会让1秒I/O超时拖慢20 ms命令刷新周期。
                sock.settimeout(SOCKET_IO_TIMEOUT_S)
                self.send_json(sock, {"type": "hello", "token": self.token,
                                      "client": "tkinter-ui-v1"})
                self.events.put({"type": "socket_connected"})
                receive_buffer = bytearray()
                next_send = time.monotonic()
                while not self.stop_event.is_set():
                    now = time.monotonic()
                    with self.state_lock:
                        linear, angular, deadman = self.command
                        pending_estop = self.pending_estop
                        self.pending_estop = False
                        release_requested = self.release_requested
                        self.release_requested = False
                        pending_actuators = self.pending_actuators[:]
                        self.pending_actuators.clear()
                    if pending_estop:
                        self.send_json(sock, {"type": "estop",
                                              "seq": self.next_sequence()})
                    if release_requested:
                        self.send_json(sock, {"type": "release",
                                              "seq": self.next_sequence()})
                    for pending_actuator in pending_actuators:
                        actuator_id, control_mode, target, maximum_rate = pending_actuator
                        self.send_json(sock, {
                            "type": "actuator", "seq": self.next_sequence(),
                            "actuator_id": actuator_id,
                            "control_mode": control_mode,
                            "target_ddeg": target,
                            "maximum_rate_ddeg_s": maximum_rate,
                        })
                    if now >= next_send:
                        self.send_json(sock, {
                            "type": "command", "seq": self.next_sequence(),
                            "linear_mm_s": linear,
                            "angular_ddeg_s": angular,
                            "deadman": deadman,
                        })
                        next_send = now + SEND_PERIOD_S
                    readable, _, exceptional = select.select(
                        [sock], [], [sock], 0)
                    if exceptional:
                        raise ConnectionError("RDK连接异常")
                    if readable:
                        chunk = sock.recv(4096)
                        if not chunk:
                            raise ConnectionError("RDK已关闭连接")
                        receive_buffer.extend(chunk)
                        while b"\n" in receive_buffer:
                            raw_line, _, remainder = receive_buffer.partition(b"\n")
                            receive_buffer = bytearray(remainder)
                            message = json.loads(raw_line.decode("utf-8"))
                            if isinstance(message, dict):
                                if message.get("type") == "telemetry":
                                    with self.state_lock:
                                        self.latest_telemetry = str(
                                            message.get("line", ""))
                                self.events.put(message)
                    time.sleep(SOCKET_LOOP_SLEEP_S)
        except Exception as error:  # UI线程只报告错误，不在这里弹窗。
            self.events.put({"type": "connection_error", "message": str(error)})
        finally:
            self.events.put({"type": "disconnected"})


class RobotRemoteUi:
    def __init__(self, root: tk.Tk, default_host: str,
                 default_port: int, default_token: str = "",
                 auto_connect: bool = False) -> None:
        self.root = root
        self.root.title("智能救援机器人 · 安全遥控")
        self.root.geometry("920x820")
        self.root.minsize(820, 740)
        self.events: queue.Queue[dict[str, Any]] = queue.Queue()
        self.client: RemoteClient | None = None
        self.keys: set[str] = set()
        self.key_release_jobs: dict[str, str] = {}
        self.mouse_control: str | None = None
        self.authenticated = False
        self.chassis_control_enabled = True
        self.connected_mode = "remote"
        self.stm32_state = ""
        self.last_applied_telemetry = ""
        self.want_connected = auto_connect
        self.closing = False

        self.host = tk.StringVar(value=default_host)
        self.port = tk.IntVar(value=default_port)
        self.token = tk.StringVar(value=default_token)
        self.speed = tk.IntVar(value=FORWARD_STANDARD_MM_S)
        self.reverse_speed = tk.IntVar(value=REVERSE_STANDARD_MM_S)
        self.turn = tk.IntVar(value=MEASURED_TURN_DDEG_S)
        self.servo_bench_confirmed = tk.BooleanVar(value=False)
        self.box_angle = tk.IntVar(value=SERVO_CENTER_DEG)
        self.camera_angle = tk.IntVar(value=SERVO_CENTER_DEG)
        self.servo_rate = tk.IntVar(value=10)
        self.speed_mode_text = tk.StringVar(
            value="直行最高3000；前进转向自动限300以保持实测紧凑半径")
        self.connection_text = tk.StringVar(value="未连接")
        self.command_text = tk.StringVar(value="停车  v=0 mm/s  ω=0.0°/s")
        self.telemetry_text = tk.StringVar(value="等待遥测")
        self.safety_text = tk.StringVar(value="认证后自动进入电脑遥控；无需PB3/PB4/PB5")
        self._build()
        self.root.bind_all("<KeyPress>", self.on_key_press)
        self.root.bind_all("<KeyRelease>", self.on_key_release)
        self.root.bind("<FocusOut>", self.on_focus_out)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(30, self.poll_events)
        self.root.after(30, self.refresh_command)
        if auto_connect:
            self.root.after(150, self.start_connection)

    def _build(self) -> None:
        style = ttk.Style()
        style.configure("Title.TLabel", font=("Microsoft YaHei UI", 18, "bold"))
        style.configure("Status.TLabel", font=("Microsoft YaHei UI", 11))
        outer = ttk.Frame(self.root, padding=18)
        outer.pack(fill="both", expand=True)
        ttk.Label(outer, text="智能救援机器人安全遥控",
                  style="Title.TLabel").pack(anchor="w")
        ttk.Label(outer, text="正式V1 WASD · 直行最高PWM1049区 · 松键停车",
                  foreground="#555").pack(anchor="w", pady=(2, 14))

        connection = ttk.LabelFrame(outer, text="RDK连接", padding=10)
        connection.pack(fill="x")
        ttk.Label(connection, text="IP").grid(row=0, column=0, sticky="w")
        ttk.Entry(connection, textvariable=self.host, width=18).grid(row=0, column=1, padx=6)
        ttk.Label(connection, text="端口").grid(row=0, column=2, sticky="w")
        ttk.Entry(connection, textvariable=self.port, width=8).grid(row=0, column=3, padx=6)
        ttk.Label(connection, text="口令").grid(row=0, column=4, sticky="w")
        ttk.Entry(connection, textvariable=self.token, show="•", width=18).grid(row=0, column=5, padx=6)
        self.connect_button = ttk.Button(connection, text="连接", command=self.toggle_connection)
        self.connect_button.grid(row=0, column=6, padx=(8, 0))
        ttk.Label(connection, textvariable=self.connection_text,
                  style="Status.TLabel").grid(row=1, column=0, columnspan=7,
                                              sticky="w", pady=(8, 0))

        settings = ttk.LabelFrame(outer, text="速度限制", padding=10)
        settings.pack(fill="x", pady=12)
        ttk.Label(settings, text="前进目标 mm/s（高速区非实测速）").grid(row=0, column=0, sticky="w")
        ttk.Scale(settings, from_=80, to=FORWARD_MAX_MM_S, variable=self.speed,
                  orient="horizontal", length=260).grid(row=0, column=1, padx=8)
        ttk.Label(settings, textvariable=self.speed, width=5).grid(row=0, column=2)
        ttk.Label(settings, textvariable=self.speed_mode_text).grid(
            row=0, column=3, padx=(10, 0), sticky="w")
        ttk.Label(settings, text="倒车目标 mm/s").grid(row=1, column=0, sticky="w")
        ttk.Scale(settings, from_=80, to=REVERSE_MAX_MM_S,
                  variable=self.reverse_speed, orient="horizontal",
                  length=260).grid(row=1, column=1, padx=8)
        ttk.Label(settings, textvariable=self.reverse_speed, width=5).grid(
            row=1, column=2)
        ttk.Label(settings, text="独立倒车滑条，最高800 mm/s").grid(
            row=1, column=3, padx=(10, 0), sticky="w")
        ttk.Label(settings, text="转向角速度 0.1°/s").grid(row=2, column=0, sticky="w")
        ttk.Scale(settings, from_=50, to=MEASURED_TURN_DDEG_S,
                  variable=self.turn, orient="horizontal", length=260).grid(
            row=2, column=1, padx=8)
        ttk.Label(settings, textvariable=self.turn, width=5).grid(row=2, column=2)

        controls = ttk.LabelFrame(outer, text="按住W/A/S/D直接控制", padding=12)
        controls.pack(fill="x")
        grid = ttk.Frame(controls)
        grid.pack()
        self._hold_button(grid, "左前弧\nA", "left", 0, 0)
        self._hold_button(grid, "前进\nW", "forward", 0, 1)
        self._hold_button(grid, "右前弧\nD", "right", 0, 2)
        self._hold_button(grid, "倒车\nS（实测300）", "reverse", 1, 0)
        stop_button = tk.Button(grid, text="普通停车\n松开方向键", bg="#f4c542",
                                activebackground="#ffd966", width=16, height=3,
                                command=self.normal_stop)
        stop_button.grid(row=1, column=1, padx=8, pady=8)
        estop_button = tk.Button(grid, text="紧急停止\n复位STM32后恢复", bg="#d62828",
                                 fg="white", activebackground="#a4161a",
                                 activeforeground="white", width=16, height=3,
                                 command=self.emergency_stop)
        estop_button.grid(row=1, column=2, padx=8, pady=8)

        actuators = ttk.LabelFrame(
            outer, text="执行机构台架（仅在底盘零速时使用）", padding=12)
        actuators.pack(fill="x", pady=(12, 0))
        ttk.Checkbutton(
            actuators,
            text="我已架空车轮、脱开舵机连杆，并使用限流BEC；允许发送舵机命令",
            variable=self.servo_bench_confirmed).grid(
                row=0, column=0, columnspan=5, sticky="w", pady=(0, 8))
        self._servo_row(actuators, "方框 PC0/JP307", 1, self.box_angle, 1)
        self._servo_row(actuators, "云台 PC1/JP308", 2, self.camera_angle, 2)
        ttk.Label(actuators, text="最大速率 °/s").grid(
            row=3, column=0, sticky="w")
        ttk.Scale(actuators, from_=1, to=SERVO_MAX_RATE_DEG_S,
                  variable=self.servo_rate, orient="horizontal",
                  length=260).grid(row=3, column=1, padx=8)
        ttk.Label(actuators, textvariable=self.servo_rate, width=5).grid(
            row=3, column=2)
        ttk.Button(actuators, text="两路回电气中位135°",
                   command=self.center_both_servos).grid(
                       row=3, column=3, padx=8)
        ttk.Button(actuators, text="关闭两路舵机脉冲",
                   command=self.disable_servos).grid(row=3, column=4, padx=8)

        ttk.Label(outer, textvariable=self.command_text,
                  style="Status.TLabel").pack(anchor="w", pady=(12, 2))
        ttk.Label(outer, textvariable=self.telemetry_text,
                  style="Status.TLabel").pack(anchor="w", pady=2)
        ttk.Label(outer, textvariable=self.safety_text, foreground="#9c2f00",
                  wraplength=710).pack(anchor="w", pady=(2, 10))
        self.log = tk.Text(outer, height=8, state="disabled", wrap="word")
        self.log.pack(fill="both", expand=True)

    def _servo_row(self, parent: ttk.LabelFrame, label: str, row: int,
                   angle: tk.IntVar, actuator_id: int) -> None:
        ttk.Label(parent, text=label).grid(row=row, column=0, sticky="w")
        ttk.Scale(parent, from_=SERVO_MIN_DEG, to=SERVO_MAX_DEG, variable=angle,
                  orient="horizontal", length=260).grid(
                      row=row, column=1, padx=8)
        ttk.Label(parent, textvariable=angle, width=5).grid(row=row, column=2)
        ttk.Button(parent, text="发送角度",
                   command=lambda: self.send_servo_target(
                       actuator_id, int(angle.get()))).grid(
                           row=row, column=3, padx=8)
        ttk.Button(parent, text="回135°",
                   command=lambda: self.send_servo_target(
                       actuator_id, SERVO_CENTER_DEG)).grid(
                           row=row, column=4, padx=8)

    def _hold_button(self, parent: ttk.Frame, text: str, action: str,
                     row: int, column: int) -> None:
        button = tk.Button(parent, text=text, width=16, height=3,
                           bg="#d8ecff", activebackground="#93c9ff")
        button.grid(row=row, column=column, padx=8, pady=8)
        button.bind("<ButtonPress-1>", lambda _event: self.mouse_press(action))
        button.bind("<ButtonRelease-1>", lambda _event: self.mouse_release())
        button.bind("<Leave>", lambda _event: self.mouse_release())

    def log_line(self, text: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        lines = int(self.log.index("end-1c").split(".")[0])
        if lines > 120:
            self.log.delete("1.0", f"{lines - 100}.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def toggle_connection(self) -> None:
        if self.client and self.client.is_alive():
            self.want_connected = False
            self.normal_stop()
            self.client.release()
            time.sleep(0.08)
            self.client.stop_event.set()
            self.connect_button.configure(text="连接")
            return
        self.want_connected = True
        self.start_connection()

    def start_connection(self) -> None:
        if self.closing or not self.want_connected:
            return
        if self.client and self.client.is_alive():
            return
        if len(self.token.get()) < 8:
            self.want_connected = False
            messagebox.showerror("口令过短", "口令至少需要8个字符，并与RDK启动参数一致。")
            return
        self.client = RemoteClient(self.host.get().strip(), int(self.port.get()),
                                   self.token.get(), self.events)
        self.client.start()
        self.connect_button.configure(text="断开")
        self.connection_text.set("正在连接……")

    def on_key_press(self, event: tk.Event) -> None:
        key = str(event.keysym).lower()
        if key in {"w", "a", "s", "d"}:
            pending_job = self.key_release_jobs.pop(key, None)
            if pending_job is not None:
                self.root.after_cancel(pending_job)
            self.keys.add(key)

    def on_key_release(self, event: tk.Event) -> None:
        key = str(event.keysym).lower()
        if key not in {"w", "a", "s", "d"}:
            return
        pending_job = self.key_release_jobs.pop(key, None)
        if pending_job is not None:
            self.root.after_cancel(pending_job)
        # Windows键盘自动重复会连续产生Release/Press。延迟50 ms确认真实松键，
        # 重复Press会取消本任务，避免长按W时周期性误发停车再重新起步。
        self.key_release_jobs[key] = self.root.after(
            KEY_RELEASE_DEBOUNCE_MS, lambda: self.finalize_key_release(key))

    def finalize_key_release(self, key: str) -> None:
        self.key_release_jobs.pop(key, None)
        self.keys.discard(key)
        linear, angular, deadman = self.desired_command()
        if not self.authenticated or self.stm32_state != "5":
            linear, angular, deadman = 0, 0, False
        if not deadman and self.client and self.client.is_alive():
            self.client.release()
        else:
            self.push_command(linear, angular, deadman)

    def on_focus_out(self, _event: tk.Event) -> None:
        self.cancel_pending_key_releases()
        self.keys.clear()
        self.mouse_control = None
        if self.client and self.client.is_alive():
            self.client.release()

    def mouse_press(self, action: str) -> None:
        if not self.authenticated:
            return
        self.mouse_control = action

    def mouse_release(self) -> None:
        self.mouse_control = None
        if self.client and self.client.is_alive():
            self.client.release()

    def desired_command(self) -> tuple[int, int, bool]:
        if not self.chassis_control_enabled:
            return 0, 0, False
        speed = int(self.speed.get())
        reverse_speed = int(self.reverse_speed.get())
        turn = int(self.turn.get())
        if self.mouse_control == "forward":
            return speed, 0, True
        if self.mouse_control == "reverse":
            return -min(reverse_speed, REVERSE_MAX_MM_S), 0, True
        if self.mouse_control == "left":
            return min(speed, FORWARD_TURN_MAX_MM_S), turn, True
        if self.mouse_control == "right":
            return min(speed, FORWARD_TURN_MAX_MM_S), -turn, True
        return compute_drive_command(self.keys, speed, turn, reverse_speed)

    def push_command(self, linear: int, angular: int, deadman: bool) -> None:
        if self.client and self.client.is_alive() and self.authenticated:
            self.client.set_command(linear, angular, deadman)

    def refresh_command(self) -> None:
        if self.client:
            latest_telemetry = self.client.get_latest_telemetry()
            if (latest_telemetry and
                    latest_telemetry != self.last_applied_telemetry):
                self.apply_telemetry(latest_telemetry, write_log=False)
        linear, angular, deadman = self.desired_command()
        if not self.authenticated or self.stm32_state != "5":
            linear, angular, deadman = 0, 0, False
        self.push_command(linear, angular, deadman)
        state = "使能" if deadman else "停车"
        self.command_text.set(
            f"当前命令：{state}  v={linear} mm/s  ω={angular / 10.0:+.1f}°/s")
        self.root.after(30, self.refresh_command)

    def apply_telemetry(self, line: str, write_log: bool = True) -> None:
        fields = parse_spd4(line)
        if not fields:
            return
        self.last_applied_telemetry = line
        self.telemetry_text.set(
            "STM32：state={state} mode={mode} phase={phase} "
            "link={link} fault={lfault} PWM={p1}/{p2}/{p3}/{p4} "
            "battery={bat}mV raw={braw}".format(
                **{key: fields.get(key, "-") for key in
                   ("state", "mode", "phase", "link", "lfault",
                    "p1", "p2", "p3", "p4", "bat", "braw")}))
        state = fields.get("state", "")
        self.stm32_state = state
        if fields.get("lfault", "0") != "0":
            self.safety_text.set("STM32已锁止故障；先排除原因，再复位控制板。")
        elif fields.get("bat", "0") == "0":
            self.safety_text.set(
                "电池ADC尚未实测标定，正式运动门保持关闭；先完成万用表/ADC对照。")
        elif state == "1":
            self.safety_text.set("等待RDK remote模式心跳；无需实体按钮。")
        elif state == "2":
            self.safety_text.set("当前是比赛启动状态，请确认RDK已切换到remote模式。")
        elif state == "3":
            self.safety_text.set("当前是比赛阵营状态；电脑遥控应自动进入state=5。")
        elif state == "4":
            self.safety_text.set("当前是比赛启动握手；电脑遥控无需PB3。")
        elif state == "5":
            self.safety_text.set("运动已开放：W前进、S倒车、A/D转向，松开即停车。")
        elif state == "7":
            self.safety_text.set("STM32已故障锁止；排除原因并复位后重新握手。")
        if write_log:
            self.log_line(line)

    def normal_stop(self) -> None:
        self.cancel_pending_key_releases()
        self.keys.clear()
        self.mouse_control = None
        if self.client and self.client.is_alive():
            self.client.release()
        self.safety_text.set("已发送普通停车；通信与安全保护继续运行。")

    def can_send_servo_command(self, require_confirmation: bool = True) -> bool:
        if not self.authenticated or self.client is None or not self.client.is_alive():
            messagebox.showerror("舵机不可用", "请先连接并完成RDK认证。")
            return False
        if self.stm32_state != "5":
            messagebox.showerror("舵机不可用", "等待STM32进入state=5后再发送。")
            return False
        linear, angular, deadman = self.desired_command()
        if deadman or linear != 0 or angular != 0:
            messagebox.showerror("底盘未停车", "请松开W/A/S/D并等待底盘完全停车。")
            return False
        if require_confirmation and not self.servo_bench_confirmed.get():
            messagebox.showerror(
                "需要台架确认",
                "请先架空车轮、脱开舵机连杆、接好限流BEC并勾选确认框。")
            return False
        return True

    def send_servo_target(self, actuator_id: int, target_deg: int) -> None:
        if not self.can_send_servo_command(require_confirmation=True):
            return
        target_deg = max(SERVO_MIN_DEG, min(SERVO_MAX_DEG, target_deg))
        maximum_rate = max(1, min(SERVO_MAX_RATE_DEG_S,
                                  int(self.servo_rate.get())))
        if actuator_id == 1:
            self.box_angle.set(target_deg)
        else:
            self.camera_angle.set(target_deg)
        assert self.client is not None
        self.client.set_actuator(actuator_id, 1, target_deg * 10,
                                 maximum_rate * 10)
        self.log_line(
            f"发送舵机{actuator_id}目标：{target_deg}°，最大{maximum_rate}°/s")

    def center_both_servos(self) -> None:
        if not self.can_send_servo_command(require_confirmation=True):
            return
        self.box_angle.set(SERVO_CENTER_DEG)
        self.camera_angle.set(SERVO_CENTER_DEG)
        maximum_rate = max(1, min(SERVO_MAX_RATE_DEG_S,
                                  int(self.servo_rate.get())))
        assert self.client is not None
        self.client.set_actuator(1, 1, SERVO_CENTER_DEG * 10,
                                 maximum_rate * 10)
        self.client.set_actuator(2, 1, SERVO_CENTER_DEG * 10,
                                 maximum_rate * 10)
        self.log_line("发送两路舵机电气中位135°")

    def disable_servos(self) -> None:
        if not self.can_send_servo_command(require_confirmation=False):
            return
        assert self.client is not None
        self.client.set_actuator(1, 0, 0, 0)
        self.client.set_actuator(2, 0, 0, 0)
        self.servo_bench_confirmed.set(False)
        self.log_line("关闭两路舵机脉冲")

    def cancel_pending_key_releases(self) -> None:
        for pending_job in self.key_release_jobs.values():
            self.root.after_cancel(pending_job)
        self.key_release_jobs.clear()

    def emergency_stop(self) -> None:
        self.normal_stop()
        if self.client and self.client.is_alive() and self.authenticated:
            self.client.estop()
            self.safety_text.set("已发送紧急停止：STM32会故障锁止，排除原因并复位后才能恢复。")
            self.log_line("发送紧急停止")

    def poll_events(self) -> None:
        while True:
            try:
                message = self.events.get_nowait()
            except queue.Empty:
                break
            message_type = message.get("type")
            if message_type == "socket_connected":
                self.connection_text.set("TCP已连接，等待口令确认……")
            elif message_type == "hello_ack":
                self.authenticated = True
                self.connected_mode = str(message.get("mode", "remote"))
                self.chassis_control_enabled = int(
                    message.get("linear_limit_mm_s", 0)) > 0
                if self.chassis_control_enabled:
                    self.connection_text.set(
                        f"已连接并认证 · {self.connected_mode}模式，等待STM32遥测")
                    self.safety_text.set(
                        "无需PB3/PB4/PB5；收到state=5后可使用WASD与舵机。")
                else:
                    self.keys.clear()
                    self.mouse_control = None
                    self.connection_text.set(
                        f"已连接并认证 · {self.connected_mode}仅舵机模式")
                    self.safety_text.set(
                        "当前servo-test只允许舵机；WASD会被忽略。需要底盘请在RDK执行sudo robot-mode remote。")
                self.log_line(f"RDK桥认证成功：{self.connected_mode}")
            elif message_type == "telemetry":
                line = str(message.get("line", ""))
                self.apply_telemetry(line)
            elif message_type == "error":
                self.log_line("RDK拒绝消息：" + str(message.get("message")))
            elif message_type == "command_rejected":
                self.normal_stop()
                detail = str(message.get("message", "命令不符合当前模式"))
                self.safety_text.set("命令已拒绝但连接保持：" + detail)
                self.log_line("RDK拒绝单条命令（未断线）：" + detail)
            elif message_type == "fault":
                self.normal_stop()
                self.safety_text.set(str(message.get("message")))
                self.log_line("安全故障：" + str(message.get("message")))
            elif message_type == "connection_error":
                self.normal_stop()
                self.connection_text.set("连接错误：" + str(message.get("message")))
                self.log_line(self.connection_text.get())
            elif message_type == "disconnected":
                self.authenticated = False
                self.chassis_control_enabled = True
                self.connected_mode = "remote"
                self.stm32_state = ""
                self.servo_bench_confirmed.set(False)
                self.keys.clear()
                self.mouse_control = None
                self.client = None
                if self.want_connected and not self.closing:
                    self.connection_text.set("连接中断，1秒后自动重连……")
                    self.connect_button.configure(text="断开")
                    self.root.after(1000, self.start_connection)
                else:
                    self.connection_text.set("已断开")
                    self.connect_button.configure(text="连接")
        self.root.after(30, self.poll_events)

    def on_close(self) -> None:
        self.closing = True
        self.want_connected = False
        self.normal_stop()
        if self.client and self.client.is_alive():
            self.client.release()
            time.sleep(0.10)
            self.client.stop_event.set()
        self.root.destroy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="救援机器人电脑遥控UI")
    parser.add_argument("--host", default="10.62.87.204")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--token", default="")
    parser.add_argument("--auto-connect", action="store_true")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    root = tk.Tk()
    RobotRemoteUi(root, args.host, args.port, args.token, args.auto_connect)
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
