# -*- coding: utf-8 -*-
"""传输层：只负责「把字节搬进来 / 搬出去 / 打一个触发脉冲」。

它 **不解析协议**（那是 dyp_protocol.py 的事），也不认识网页。两个实现：

    SerialLink     真串口（pyserial），支持用字节 / RTS / DTR 触发 UART 受控测距
    SimulatorLink  无硬件时的假模组：同时会说 UART 受控和 Modbus 两种协议，
                   会按时延回包、会响应寄存器读写 —— 用来演示和自测

以后 ESP32-S3 通过 USB-CDC / WiFi 把字节送上来，也只需要在这里再加一个实现。
"""

from __future__ import annotations

import math
import os
import random
import threading
import time
from typing import Dict, List, Optional, Tuple

from .dyp_protocol import (
    BAUD_CODES, POLL_PROFILES, REG_ADDRESS, REG_ANGLE_LEVEL, REG_BAUD,
    REG_ECHO1, REG_OUTPUT_FORMAT, REG_PROCESSED, REG_RANGE, REG_REALTIME,
    REG_SLEEP, build_uart_frame, crc16_modbus, decode_modbus_request,
)


# --------------------------------------------------------------------------
# 精确延时：Windows 上 time.sleep() 粒度是 15.6ms，模拟器用它把回包时延钉准
# --------------------------------------------------------------------------
def _sleep_until(deadline_ns: int) -> None:
    remain = deadline_ns - time.perf_counter_ns()
    while remain > 0:
        time.sleep(remain / 1e9)     # sleep 会释放 GIL，不跟 SSE 线程抢锁
        remain = deadline_ns - time.perf_counter_ns()


def _raise_timer_resolution() -> None:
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


class DypLink:
    """字节管道接口。"""

    label: str = "?"

    def read(self) -> bytes:
        """最多阻塞约 20ms，返回这一段收到的字节（可能为空）。"""
        raise NotImplementedError

    def write(self, data: bytes) -> int:
        raise NotImplementedError

    def trigger(self, method: str = "byte") -> int:
        """UART 受控模式：给模组 RX 脚一个低脉冲。

        默认实现是「往 TX 发一个 0x00 字节」：115200 下这个字节里的 9 个低位
        就是约 78µs 的显性电平，足够模组识别成触发。串口适配器的 TX 要接到
        模组 RX 才能这么干（常见接法）。
        """
        if method == "none":
            return 0
        return self.write(b"\x00")

    def close(self) -> None:
        raise NotImplementedError

    def drain(self) -> None:
        """丢掉接收缓冲里的存货（换协议探测前先清干净）。"""
        return None

    def set_baud(self, baud: int) -> None:
        """本端跟随模组换波特率。"""
        return None

    def info(self) -> Dict[str, object]:
        return {"label": self.label, "open": True}


# --------------------------------------------------------------------------
# 真串口
# --------------------------------------------------------------------------
class SerialLink(DypLink):
    def __init__(self, port: str, baud: int = 115200) -> None:
        try:
            import serial
        except ModuleNotFoundError as exc:
            raise RuntimeError(
                "缺少 pyserial（当前解释器没装依赖）。请在 "
                "ultrasonic_distance_sensor/web_debugger/ 下运行 `uv run python server.py`，"
                "或在仓库根目录用 `uv run --project ultrasonic_distance_sensor\\web_debugger "
                "python ultrasonic_distance_sensor\\web_debugger\\server.py`。"
            ) from exc

        self.port = port
        self.baud = int(baud)
        self.label = f"{port} @ {self.baud}"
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
        ser = self._ser
        if ser is None or not ser.is_open:
            return 0
        try:
            return ser.write(data) or len(data)
        except Exception:
            self._broken = True
            return 0

    def trigger(self, method: str = "byte") -> int:
        if method == "none":
            return 0
        if method == "byte":
            return self.write(b"\x00")
        ser = self._ser
        if ser is None or not ser.is_open:
            return 0
        try:
            if method == "rts":
                # 有些 USB-TTL 的 RTS 引到了模组 RX：拉低再拉高就是触发脉冲
                ser.rts = True
                time.sleep(0.0002)
                ser.rts = False
            elif method == "dtr":
                ser.dtr = True
                time.sleep(0.0002)
                ser.dtr = False
            else:
                return self.write(b"\x00")
            return 1
        except Exception:
            self._broken = True
            return 0

    def close(self) -> None:
        ser, self._ser = self._ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

    def drain(self) -> None:
        ser = self._ser
        if ser is not None and ser.is_open:
            try:
                ser.reset_input_buffer()
            except Exception:
                pass

    def set_baud(self, baud: int) -> None:
        ser = self._ser
        self.baud = int(baud)
        self.label = f"{self.port} @ {self.baud}"
        if ser is not None and ser.is_open:
            ser.baudrate = int(baud)
            try:
                ser.reset_input_buffer()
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
class SimulatorLink(DypLink):
    """假模组：同一根线同时讲两种协议。

    - 收到合法 Modbus 请求（0x03/0x06）就按 20ms / 135ms 的响应时间回包；
    - 收到别的字节（比如 0x00 触发脉冲）就当成 UART 触发，18ms 后吐 4 字节帧；
    - 距离数据是一条「机器人慢慢靠近障碍」的曲线，偶尔一次无回波（0mm），
      还有一点噪声和回波幅值，足够让曲线和统计看起来像真的。
    """

    def __init__(self, uart_latency_us: int = 18_000) -> None:
        self.label = "模拟模组（UART 触发 + Modbus）"
        self.uart_latency_us = uart_latency_us
        _raise_timer_resolution()
        self._t0 = time.perf_counter_ns()
        self._lock = threading.Lock()
        self._queue: List[Tuple[int, bytes]] = []      # (到期时刻 ns, 字节)
        self._rand = random.Random(20261123)
        self._sent = 0
        # 寄存器镜像（可被 0x06 改写）
        self.regs: Dict[int, int] = {
            REG_ADDRESS: 0x01,
            REG_BAUD: 0x09,
            REG_OUTPUT_FORMAT: 0x00,
            REG_ANGLE_LEVEL: 0x04,
            REG_RANGE: 10000,
        }
        self._no_echo_countdown = 0
        self._echo3_on = True
        self._echo3_flip_at = 0.0
        self._writes: List[Tuple[int, int]] = []

    # ------------------------------ 波形 ------------------------------
    def _measure(self) -> Tuple[int, Tuple[int, int, int], Tuple[int, int, int]]:
        """返回 (主距离 mm, 三个回波距离, 三个幅值 mv)。"""
        t = (time.perf_counter_ns() - self._t0) / 1e9

        # 慢慢靠近：1200mm 附近摆动 + 缓慢下降 + 噪声
        base = 1250 - 450 * (0.5 - 0.5 * math.cos(2 * math.pi * 0.03 * t))
        wobble = 45 * math.sin(2 * math.pi * 0.31 * t)
        noise = self._rand.gauss(0, 3.5)
        d = max(60, int(base + wobble + noise))

        # 每 9 秒左右制造一次「无回波」，用来演示有效性判色
        if self._no_echo_countdown <= 0 and self._rand.random() < 0.004:
            self._no_echo_countdown = 1
        if self._no_echo_countdown > 0:
            self._no_echo_countdown -= 1
            return 0, (0, 0, 0), (0, 0, 0)

        echo2 = d + int(abs(self._rand.gauss(90, 25)))
        # 第 3 回波时有时无，但保持几秒不翻转 —— 每帧都随机跳变的话
        # 曲线会变成一片锯齿，不像真实回波，也不好看
        if t > self._echo3_flip_at:
            self._echo3_on = self._rand.random() < 0.7
            self._echo3_flip_at = t + self._rand.uniform(2.5, 6.0)
        echo3 = (d + int(abs(self._rand.gauss(260, 60)))) if self._echo3_on else 0
        # 越近回波越强
        amp1 = max(30, min(4000, int(3600 - d * 1.4 + self._rand.gauss(0, 40))))
        amp2 = max(0, int(amp1 * 0.55 + self._rand.gauss(0, 25)))
        amp3 = 0 if echo3 == 0 else max(0, int(amp1 * 0.3 + self._rand.gauss(0, 20)))
        d = min(d, self.regs.get(REG_RANGE, 10000) + 200)
        return d, (d, echo2, echo3), (amp1, amp2, amp3)

    def _queue_after(self, delay_us: int, payload: bytes) -> None:
        due = time.perf_counter_ns() + delay_us * 1000
        with self._lock:
            if len(self._queue) > 64:          # 没人读就别无限堆
                self._queue.pop(0)
            self._queue.append((due, payload))
            self._queue.sort(key=lambda x: x[0])

    # ------------------------------ 协议 ------------------------------
    def trigger(self, method: str = "byte") -> int:
        if method == "none":
            return 0
        d, _, _ = self._measure()
        self._queue_after(self.uart_latency_us, build_uart_frame(d))
        return 1

    def write(self, data: bytes) -> int:
        req = decode_modbus_request(data)
        if req is None:
            # 不是 Modbus，就按「UART 触发脉冲」处理
            return self.trigger("byte")

        addr = self.regs.get(REG_ADDRESS, 1)
        if req.addr not in (addr, 0xFF):
            return len(data)          # 地址不对，真模组装死

        if req.func == 0x06:
            with self._lock:
                self.regs[req.reg] = req.value
                self._writes.append((req.reg, req.value))
            self._queue_after(3_000, data)     # 从机原样回显
            return len(data)

        # 0x03 读：一次读多个寄存器时必须来自同一次测距，否则回波1/回波2
        # 会是两个瞬间的值，画在图上自相矛盾。
        d, echoes, amps = self._measure()
        values = [self._resolve_reg(req.reg + i, d, echoes, amps)
                  for i in range(req.count)]
        body = bytes([req.addr, 0x03, req.count * 2])
        for v in values:
            body += bytes([(v >> 8) & 0xFF, v & 0xFF])
        crc = crc16_modbus(body)
        latency = 135_000 if req.reg == REG_PROCESSED else 20_000
        self._queue_after(latency, body + bytes([crc & 0xFF, crc >> 8]))
        return len(data)

    def _resolve_reg(self, reg: int, d: int, echoes: Tuple[int, int, int],
                     amps: Tuple[int, int, int]) -> int:
        if reg in (REG_REALTIME, REG_PROCESSED):
            return d & 0xFFFF
        for i in range(3):
            if reg == REG_ECHO1 + i:
                return echoes[i] & 0xFFFF
            if reg == REG_ECHO1 + 3 + i:
                return amps[i] & 0xFFFF
        return self.regs.get(reg, 0) & 0xFFFF

    # ------------------------------ 读写 ------------------------------
    def read(self) -> bytes:
        deadline = time.perf_counter_ns() + 20_000_000   # 最多等 20ms
        while True:
            now = time.perf_counter_ns()
            with self._lock:
                if self._queue and self._queue[0][0] <= now:
                    _, payload = self._queue.pop(0)
                    self._sent += len(payload)
                    return payload
                earliest = self._queue[0][0] if self._queue else None
            if earliest is not None and earliest < deadline:
                _sleep_until(earliest + 100_000)     # 等到期，多留 0.1ms 余量
                continue
            time.sleep(0.002)
            return b""

    def close(self) -> None:
        _restore_timer_resolution()

    def drain(self) -> None:
        with self._lock:
            self._queue.clear()

    def set_baud(self, baud: int) -> None:
        code = next((k for k, v in BAUD_CODES.items() if v == int(baud)), None)
        if code is not None:
            self.regs[REG_BAUD] = code

    def info(self) -> Dict[str, object]:
        return {
            "label": self.label,
            "open": True,
            "kind": "simulator",
            "port": "（模拟）",
            "baud": BAUD_CODES.get(self.regs.get(REG_BAUD, 9), 115200),
        }


# --------------------------------------------------------------------------
# 串口枚举
# --------------------------------------------------------------------------
def list_ports() -> List[Dict[str, str]]:
    """列出可用串口，并给出「像不像 USB 转串口」的提示。"""
    try:
        from serial.tools import list_ports as lp
    except Exception:
        return []
    hint_kw = ("ch340", "ch341", "ch343", "cp210", "ftdi", "ft232", "usb-serial",
               "usb serial", "usb 串行", "silicon labs", "prolific", "pl2303",
               "uart", "usb")
    out = []
    for p in lp.comports():
        desc = (p.description or "").strip()
        hwid = p.hwid or ""
        low = f"{desc} {hwid}".lower()
        # 蓝牙虚拟串口基本不可能是这个模组，排最后
        bluetooth = "bthenum" in low or "bluetooth" in low
        likely = (not bluetooth) and any(k in low for k in hint_kw)
        out.append({
            "port": p.device,
            "description": desc,
            "hwid": hwid,
            "likely": "yes" if likely else "no",
            "bluetooth": "yes" if bluetooth else "no",
        })
    out.sort(key=lambda d: (d["likely"] != "yes", d["bluetooth"] == "yes", d["port"]))
    return out


def open_link(port: Optional[str] = None, baud: int = 115200,
              simulate: bool = False) -> DypLink:
    if simulate:
        return SimulatorLink()
    if not port:
        raise ValueError("未指定串口")
    return SerialLink(port, baud)


# 供 server.py 组装轮询请求时参考（避免它自己写死寄存器地址）
PROFILE_REGISTERS = {
    name: (int(spec["reg"]), int(spec["count"]))  # type: ignore[arg-type]
    for name, spec in POLL_PROFILES.items()
}
