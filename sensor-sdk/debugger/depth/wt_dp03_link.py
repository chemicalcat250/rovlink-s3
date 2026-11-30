# -*- coding: utf-8 -*-
"""WT-DP03 串口链路层：真实串口（pyserial）+ 可应答 AT 指令的模拟器。

职责边界
--------
    wt_dp03_protocol.py   协议解析（纯逻辑，可迁移 ESP32-S3）
    wt_dp03_link.py       只管「字节怎么进出串口」（本文件）
    server.py             Web 服务 + 调度
    static/*              网页

本文件不解析协议、不认识 HTTP。它只向上提供三个方法：

    link.read()   -> bytes     读一段（没有数据时短暂阻塞）
    link.write(b) -> int       写一段
    link.info()   -> dict      给网页显示的状态

模拟器（SimLink）
-----------------
不接传感器也能把整条链路跑通：它按压力-深度物理关系生成 ASCII 行，并会
真正应答 AT / AT+CFG / AT+EXIT / AT+INIT / AT+RRATE / AT+KFILT。所以网页上的
「连接 / 发指令 / 校准 / 改速率」都能在没有硬件时验证。

启动：
    python server.py --simulate
"""

from __future__ import annotations

import math
import time
from typing import Any, Dict, List, Optional

# 只 import 常量，不碰串口（让模拟器/单元测试不需要 pyserial）
from .wt_dp03_protocol import DENSITY_SEA, GRAVITY, RRATE_MAX, RRATE_MIN, BAUD_DEFAULT

__all__ = [
    "LinkError", "list_ports", "open_link", "SerialLink", "SimLink",
    "SURFACE_KPA",
]

SURFACE_KPA = 101.325      # 模拟器水面大气压


class LinkError(RuntimeError):
    """串口打不开 / 读写失败，消息直接给用户看。"""


def _serial_module():
    """延迟导入 pyserial：模拟器和协议测试不需要它。"""
    try:
        import serial  # type: ignore
    except ImportError as exc:  # pragma: no cover - 取决于环境
        raise LinkError(
            "缺少 pyserial。请在 web_debugger 目录执行：uv sync "
            "（或 pip install pyserial）"
        ) from exc
    return serial


def list_ports() -> List[Dict[str, Any]]:
    """枚举串口；pyserial 不可用时返回空表而不是抛异常（网页仍能进模拟模式）。"""
    try:
        from serial.tools import list_ports as lp  # type: ignore
    except ImportError:
        return []
    out: List[Dict[str, Any]] = []
    try:
        for p in lp.comports():
            out.append({
                "port": p.device,
                "description": p.description or "",
                "hwid": p.hwid or "",
                "bluetooth": "yes" if "BTHENUM" in (p.hwid or "").upper() else "no",
            })
    except Exception:  # noqa: BLE001 - 枚举失败不该让页面打不开
        return []
    out.sort(key=lambda d: d["port"])
    return out


def open_link(port: Optional[str], baud: int = BAUD_DEFAULT,
              simulate: bool = False) -> Any:
    """按参数打开真串口或模拟器。"""
    if simulate:
        return SimLink(baud=baud)
    if not port:
        raise LinkError("没有指定串口（或勾选「模拟」）")
    return SerialLink(port=port, baud=baud)


# ==========================================================================
# 真实串口
# ==========================================================================

class SerialLink:
    def __init__(self, port: str, baud: int = BAUD_DEFAULT) -> None:
        serial = _serial_module()
        self.port = port
        self.baud = int(baud)
        from serial.tools import list_ports

        self._esp_bridge = any(
            item.device.casefold() == port.casefold()
            and (item.vid, item.pid) == (0x303A, 0x1001)
            for item in list_ports.comports()
        )
        self._next_bridge_request = 0.0
        try:
            self._ser = serial.Serial(
                port=port,
                baudrate=self.baud,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=0.02,          # 读超时：给读线程一个可退出的节拍
                write_timeout=0.5,
            )
        except serial.SerialException as exc:
            msg = str(exc)
            if "Access is denied" in msg or "拒绝访问" in msg or "busy" in msg.lower():
                msg += "（串口被别的程序占用了：关掉串口调试助手/另一个调试页再试）"
            raise LinkError(f"打开 {port} 失败：{msg}") from exc
        except ValueError as exc:
            raise LinkError(f"串口参数不对：{exc}") from exc

        # CH340/CP210x 打开后往往要几十毫秒才稳定，先等一会再清一次输入缓冲
        time.sleep(0.12)
        try:
            self._ser.reset_input_buffer()
        except Exception:  # noqa: BLE001
            pass

    def read(self, size: int = 4096) -> bytes:
        try:
            now = time.monotonic()
            if self._esp_bridge and now >= self._next_bridge_request:
                self._ser.write(b"@I2C-DEPTH\n")
                self._next_bridge_request = now + 1.0
            n = self._ser.in_waiting
            if n:
                return self._ser.read(min(size, max(1, n)))
            return self._ser.read(1)
        except Exception as exc:  # noqa: BLE001
            raise LinkError(f"读串口失败：{exc}") from exc

    def write(self, data: bytes) -> int:
        if self._esp_bridge:
            raise LinkError("ESP32 I2C bridge supports telemetry only")
        try:
            return int(self._ser.write(data))
        except Exception as exc:  # noqa: BLE001
            raise LinkError(f"写串口失败：{exc}") from exc

    def drain(self) -> None:
        try:
            self._ser.reset_input_buffer()
        except Exception:  # noqa: BLE001
            pass

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:  # noqa: BLE001
            pass

    def info(self) -> Dict[str, Any]:
        try:
            is_open = bool(self._ser.is_open)
        except Exception:  # noqa: BLE001
            is_open = False
        return {
            "label": f"{self.port} @ {self.baud}",
            "port": self.port,
            "baud": self.baud,
            "simulate": False,
            "espBridge": self._esp_bridge,
            "open": is_open,
        }


# ==========================================================================
# 模拟器
# ==========================================================================

class SimLink:
    """会应答 AT 指令的假传感器。

    生成的数据不是随机数：压力由深度按 p = p0 + rho*g*h/1000 算出，
    温度随深度轻微下降；`Deep` 按「上次校准点」计算，所以点 AT+INIT 会把
    当前点重新记成 0 m —— 和真机行为一致。
    """

    def __init__(self, baud: int = BAUD_DEFAULT, rate_ms: int = 1000,
                 noise: float = 0.0) -> None:
        self.baud = int(baud)
        self._rate_s = max(RRATE_MIN, min(RRATE_MAX, int(rate_ms))) / 1000.0
        self._kfilt = 0.0
        self._config = False
        self._noise = max(0.0, min(0.05, float(noise)))

        self._t0 = time.monotonic()
        self._next_emit = self._t0 + 0.05
        self._out = bytearray()

        # 模拟「上次校准时的压力」：开机在空气里，所以 Deep 从 0 开始
        self._zero_kpa = SURFACE_KPA
        self._depth_ema: Optional[float] = None
        self._pending: List[bytes] = []

    # ------------------------------ 读 ------------------------------
    def read(self, size: int = 4096) -> bytes:
        now = time.monotonic()

        for chunk in self._pending:
            self._out.extend(chunk)
        self._pending.clear()

        if not self._config:
            # 到点就吐一行；如果因为卡顿落后太多，直接对齐到当前时刻，避免补发一串
            guard = 0
            while now >= self._next_emit and guard < 8:
                self._out.extend(self._telemetry_line(now))
                self._next_emit += self._rate_s
                guard += 1
            if self._next_emit < now - 2 * self._rate_s:
                self._next_emit = now + self._rate_s

        data = bytes(self._out[:max(1, size)])
        del self._out[:len(data)]
        return data

    def _telemetry_line(self, now: float) -> bytes:
        t = now - self._t0
        # 缓慢下潜再上浮：0 ~ 2.5 m，周期 45 s
        depth_true = 2.5 * (0.5 - 0.5 * math.cos(2 * math.pi * t / 45.0))
        depth_true += 0.03 * math.sin(t / 2.7)
        if self._noise:
            depth_true += self._noise * math.sin(t * 37.0)  # 高频噪声，便于看滤波

        # 传感器内部 Deep = 相对上次校准点的深度
        depth_sensor = (SURFACE_KPA + depth_true * DENSITY_SEA * GRAVITY / 1000.0
                        - self._zero_kpa) * 1000.0 / (DENSITY_SEA * GRAVITY)

        if self._kfilt > 0.0:
            if self._depth_ema is None:
                self._depth_ema = depth_sensor
            else:
                alpha = max(0.001, 1.0 - self._kfilt)
                self._depth_ema += (depth_sensor - self._depth_ema) * alpha
            depth_sensor = self._depth_ema

        temp = 29.6 + 0.7 * math.sin(t / 17.0) - 0.02 * depth_true
        pressure = SURFACE_KPA + depth_true * DENSITY_SEA * GRAVITY / 1000.0

        if self._noise and (int(t * 10) % 997 == 0):
            # 极少量噪声行，便于验证坏行统计（默认 noise=0 不出现）
            return b"UART-NOISE ff fe 00\r\n"

        line = (f"Temperature:{temp:.3f},Pressure:{pressure:.5f} kPa,"
                f"Deep:{depth_sensor:.3f} m\r\n")
        return line.encode("ascii")

    # ------------------------------ 写 ------------------------------
    def write(self, data: bytes) -> int:
        text = data.decode("ascii", "ignore")
        for raw in text.replace("\r", "").split("\n"):
            cmd = raw.strip()
            if cmd:
                self._handle(cmd)
        return len(data)

    def _reply(self, text: str) -> None:
        self._pending.append((text + "\r\n").encode("ascii"))

    def _handle(self, cmd: str) -> None:
        upper = cmd.upper()

        if upper == "AT":
            self._reply("OK")
            return
        if upper == "AT+CFG":
            self._config = True
            self._reply("+CFG")
            return
        if upper == "AT+EXIT":
            self._config = False
            self._next_emit = time.monotonic() + self._rate_s
            self._reply("+EXIT")
            return
        if upper == "AT+RESET":
            self._config = False
            self._t0 = time.monotonic()
            self._next_emit = self._t0 + self._rate_s
            self._zero_kpa = SURFACE_KPA
            self._depth_ema = None
            return
        if upper == "AT+INIT":
            self._zero_kpa = SURFACE_KPA + self._current_depth() * DENSITY_SEA * GRAVITY / 1000.0
            self._depth_ema = None
            self._reply("+INIT")
            return
        if upper == "AT+RRATE?":
            self._reply(f"+RRATE={int(round(self._rate_s * 1000))}")
            return
        if upper.startswith("AT+RRATE="):
            try:
                ms = int(round(float(upper.split("=", 1)[1])))
            except ValueError:
                self._reply("ERROR")
                return
            if RRATE_MIN <= ms <= RRATE_MAX:
                self._rate_s = ms / 1000.0
                self._next_emit = time.monotonic() + self._rate_s
                self._reply(f"+RRATE={ms}")
            else:
                self._reply("ERROR")
            return
        if upper == "AT+KFILT?":
            self._reply(f"+KFILT={self._kfilt:.2f}")
            return
        if upper.startswith("AT+KFILT="):
            try:
                k = float(upper.split("=", 1)[1])
            except ValueError:
                self._reply("ERROR")
                return
            if 0.0 <= k <= 1.0:
                self._kfilt = k
                self._depth_ema = None
                self._reply(f"+KFILT={k:.2f}")
            else:
                self._reply("ERROR")
            return

        self._reply("ERROR")

    def _current_depth(self) -> float:
        t = time.monotonic() - self._t0
        d = 2.5 * (0.5 - 0.5 * math.cos(2 * math.pi * t / 45.0))
        return max(0.0, d + 0.03 * math.sin(t / 2.7))

    # ------------------------------ 其它 ------------------------------
    def drain(self) -> None:
        self._out.clear()

    def close(self) -> None:
        self._out.clear()

    def info(self) -> Dict[str, Any]:
        return {
            "label": f"模拟器 @ {int(round(self._rate_s * 1000))}ms",
            "port": "SIM",
            "baud": self.baud,
            "simulate": True,
            "open": True,
            "rateMs": int(round(self._rate_s * 1000)),
            "kfilt": round(self._kfilt, 2),
            "configMode": self._config,
        }
