# -*- coding: utf-8 -*-
"""传输层：只负责「把字节搬进来 / 搬出去」。

它 **不解析协议**（那是 imu_protocol.py 的事），也不认识网页。
两个实现：

    SerialLink     真串口（pyserial）
    SimulatorLink  无硬件时的假模块：按 100Hz 吐出和真模块一模一样的字节流，
                   并且会响应 0x60/0x80/0x70/0x71 下行指令 —— 用来演示和自测。

以后 ESP32-S3 通过 USB-CDC / WiFi 把字节送上来，也只需要在这里再加一个实现。
"""

from __future__ import annotations

import math
import os
import struct
import threading
import time
from typing import Dict, List, Optional

from .imu_protocol import (
    ACCEL_SCALE, FUNC_BARO, FUNC_EULER, FUNC_QUAT, FUNC_RAW,
    GYRO_SCALE, MAG_SCALE, build_command,
)


# --------------------------------------------------------------------------
# 精确延时：Windows 上 time.sleep() 粒度是 15.6ms，100Hz 会被拖成 64Hz，
# 模拟器用它来把节拍钉准（只对最后 1.2ms 忙等，开销可忽略）。
# --------------------------------------------------------------------------
def _sleep_until(deadline_ns: int) -> None:
    """等到 deadline。

    这里刻意用 sleep 而不是「睡到最后 1ms 再忙等」的写法：忙等不释放 GIL，
    会和 SSE 推送线程抢解释器锁，每帧被拖到 15.6ms（实测从 100Hz 掉到 64Hz）。
    sleep 会释放 GIL，配合 timeBeginPeriod(1) 精度足够。
    """
    remain = deadline_ns - time.perf_counter_ns()
    while remain > 0:
        time.sleep(remain / 1e9)
        remain = deadline_ns - time.perf_counter_ns()


def _raise_timer_resolution() -> None:
    """把 Windows 的系统定时器粒度从 15.6ms 提到 1ms。

    不调这个，`time.sleep(9ms)` 实际会睡 15.6ms，模拟器只能跑到 ~64Hz。
    只影响模拟器；真串口是靠驱动阻塞收数据的，不吃这一套。
    """
    if os.name != "nt":
        return
    try:
        import ctypes

        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


def _restore_timer_resolution() -> None:
    if os.name != "nt":
        return
    try:
        import ctypes

        ctypes.windll.winmm.timeEndPeriod(1)
    except Exception:
        pass


class ImuLink:
    """字节管道接口。"""

    label: str = "?"

    def read(self) -> bytes:
        """最多阻塞约 20ms，返回这一段收到的字节（可能为空）。"""
        raise NotImplementedError

    def write(self, data: bytes) -> int:
        raise NotImplementedError

    def close(self) -> None:
        raise NotImplementedError

    def info(self) -> Dict[str, object]:
        return {"label": self.label, "open": True}


# --------------------------------------------------------------------------
# 真串口
# --------------------------------------------------------------------------
class SerialLink(ImuLink):
    def __init__(self, port: str, baud: int = 115200) -> None:
        try:
            # 延迟导入：没有 pyserial 时本模块仍可被导入/测试
            import serial
        except ModuleNotFoundError as exc:
            # 最常见的翻车方式：站在仓库根目录跑 uv run，uv 找不到本目录的
            # pyproject.toml，就用了个不带依赖的临时环境。
            raise RuntimeError(
                "缺少 pyserial（当前解释器没装依赖）。请在 yabo_ImuSerial/web_debugger/ "
                "目录下运行 `uv run python server.py`，或在仓库根目录用 "
                "`uv run --project yabo_ImuSerial\\web_debugger python "
                "yabo_ImuSerial\\web_debugger\\server.py`；环境已损坏就先 `uv sync` 重装。"
            ) from exc

        self.port = port
        self.baud = int(baud)
        from serial.tools import list_ports

        self._esp_bridge = any(
            item.device.casefold() == port.casefold()
            and (item.vid, item.pid) == (0x303A, 0x1001)
            for item in list_ports.comports()
        )
        self._next_bridge_request = 0.0
        self.label = f"{port} @ {self.baud}"
        # timeout=0 为非阻塞；读线程用 read(1) 阻塞等待首字节，再一次性抽干
        self._ser = serial.Serial(
            port=port,
            baudrate=self.baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.05,
            exclusive=True,
        )
        self._ser.reset_input_buffer()
        self._broken = False

    def read(self) -> bytes:
        ser = self._ser
        if ser is None or not ser.is_open:
            return b""
        try:
            now = time.monotonic()
            if self._esp_bridge and now >= self._next_bridge_request:
                ser.write(b"@I2C-IMU\n")
                self._next_bridge_request = now + 1.0
            first = ser.read(1)          # 阻塞到有 1 字节或 50ms 超时
            if not first:
                return b""
            extra = ser.in_waiting
            if extra > 0:
                return first + ser.read(extra)
            return first
        except Exception:                # 拔线会抛 SerialException
            self._broken = True
            return b""

    def write(self, data: bytes) -> int:
        if self._esp_bridge:
            return 0
        ser = self._ser
        if ser is None or not ser.is_open:
            return 0
        try:
            return ser.write(data) or len(data)
        except Exception:
            return 0

    def close(self) -> None:
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def info(self) -> Dict[str, object]:
        return {
            "label": self.label,
            "open": bool(self._ser and self._ser.is_open and not self._broken),
            "kind": "serial",
            "port": self.port,
            "baud": self.baud,
        }


# --------------------------------------------------------------------------
# 模拟器（无硬件演示 / 自动化测试）
# --------------------------------------------------------------------------
class SimulatorLink(ImuLink):
    """假模块：按真实时序吐 0x04 + 0x16 + 0x26 三帧（和实测的六轴模块一致）。

    - 角速度是几条正弦 + 噪声，积分不太严格，但足够演示曲线与角加速度；
    - 加速度按重力在三轴上的投影算，所以倾角变化时 |a|≈1g；
    - 磁力计恒为 0（真模块是六轴款，实测就是 0）；
    - 会响应下行指令：0x60 改频率、0x80 回版本、0x70/0x71 回校准成功。
    """

    def __init__(self, rate_hz: int = 100) -> None:
        self.rate = max(10, min(100, int(rate_hz)))
        self.label = f"模拟器 @ {self.rate}Hz"
        _raise_timer_resolution()
        self._t0 = time.perf_counter_ns()
        self._next = self._t0
        self._replies = bytearray()
        self._lock = threading.Lock()
        self._sent = 0

    # ------------------------------------------------------------
    def _wave(self, t: float) -> bytes:
        # 角速度（度/秒）—— 手晃动量级
        wx = 25.0 * math.sin(2 * math.pi * 0.35 * t) + 3.0 * math.sin(2 * math.pi * 3.1 * t)
        wy = 18.0 * math.cos(2 * math.pi * 0.21 * t) + 2.0 * math.cos(2 * math.pi * 4.3 * t)
        wz = 45.0 * math.sin(2 * math.pi * 0.07 * t)
        # 姿态（度）—— 用近似解析式，避免把噪声积分成漂移
        roll = 12.0 * math.sin(2 * math.pi * 0.17 * t)
        pitch = 9.0 * math.cos(2 * math.pi * 0.11 * t)
        yaw = (t * 1.5) % 360.0

        gx = int(wx / (2000.0 / 32767.0))
        gy = int(wy / (2000.0 / 32767.0))
        gz = int(wz / (2000.0 / 32767.0))

        # 重力投影：|a| 恒为 1g
        rr, pp = math.radians(roll), math.radians(pitch)
        ax = -math.sin(pp)
        ay = math.sin(rr) * math.cos(pp)
        az = math.cos(rr) * math.cos(pp)
        a_lsb = [int(a / ACCEL_SCALE) for a in (ax, ay, az)]

        raw = build_command(
            FUNC_RAW, struct.pack("<9h", a_lsb[0], a_lsb[1], a_lsb[2], gx, gy, gz, 0, 0, 0)
        )
        quat = build_command(
            FUNC_QUAT,
            struct.pack("<4f", *self._quat_from_euler(rr, pp, math.radians(yaw))),
        )
        euler = build_command(
            FUNC_EULER, struct.pack("<3f", rr, pp, math.radians(yaw))
        )
        return raw + quat + euler

    @staticmethod
    def _quat_from_euler(roll: float, pitch: float, yaw: float):
        cr, sr = math.cos(roll / 2), math.sin(roll / 2)
        cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
        cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
        return (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        )

    # ------------------------------------------------------------
    def read(self) -> bytes:
        now = time.perf_counter_ns()
        period = int(1e9 / self.rate)

        # 等下一个采样点（真实地按时序到达，才能演示「帧间隔」与 alpha 差分）
        if now < self._next:
            _sleep_until(self._next)
            now = time.perf_counter_ns()

        out = bytearray()
        with self._lock:
            if self._replies:
                out += self._replies
                self._replies.clear()

        t = (now - self._t0) / 1e9
        out += self._wave(t)
        self._sent += 1

        # 下一次的截止时间：正常情况下按节拍累加；但如果已经明显落后，就从
        # 「现在」重新起算 —— 否则会把欠下的采样点连珠炮式补发，两次 read
        # 挤在几微秒内，dt≈0 会让角加速度全部作废（真机不会这样）。
        self._next += period
        if self._next - now < period * 0.6:
            self._next = now + period
        return bytes(out)

    def write(self, data: bytes) -> int:
        """解析下行指令并做出反应（证明命令链路是通的）。"""
        # 用协议层的解码器来解自己发出去的指令，保证格式一致
        from .imu_protocol import FrameDecoder

        dec = FrameDecoder()
        for f in dec.feed(data, time.perf_counter_ns() // 1000):
            with self._lock:
                if f.func == 0x60 and len(f.payload) >= 1:
                    self.rate = max(10, min(100, f.payload[0]))
                    self.label = f"模拟器 @ {self.rate}Hz"
                elif f.func == 0x80:
                    self._replies += build_command(0x01, bytes([1, 0, 0]))
                elif f.func in (0x70, 0x71, 0x73):
                    self._replies += build_command(0x81, bytes([f.func, 0x01]))
        return len(data)

    def close(self) -> None:
        _restore_timer_resolution()

    def info(self) -> Dict[str, object]:
        return {
            "label": self.label,
            "open": True,
            "kind": "simulator",
            "baud": self.rate * 610,  # 只是显示个概念值
            "port": "（模拟）",
        }


# --------------------------------------------------------------------------
# 串口枚举
# --------------------------------------------------------------------------
def list_ports() -> List[Dict[str, str]]:
    """列出可用串口，并给出「像不像 IMU」的提示（CH340/CP210x/FTDI 最常见）。"""
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return []
    hint_kw = ("ch340", "ch341", "cp210", "ftdi", "usb-serial", "usb serial",
               "silicon labs", "uart", "prolific", "pl2303")
    out = []
    for p in lp.comports():
        desc = (p.description or "").strip()
        low = f"{desc} {p.hwid or ''}".lower()
        out.append({
            "port": p.device,
            "description": desc,
            "hwid": p.hwid or "",
            "likely": "yes" if any(k in low for k in hint_kw) else "no",
        })
    # 像 IMU 的排前面
    out.sort(key=lambda d: (d["likely"] != "yes", d["port"]))
    return out


def open_link(
    port: Optional[str] = None,
    baud: int = 115200,
    simulate: bool = False,
    simulate_rate: int = 100,
) -> ImuLink:
    if simulate:
        return SimulatorLink(simulate_rate)
    if not port:
        raise ValueError("未指定串口")
    return SerialLink(port, baud)
