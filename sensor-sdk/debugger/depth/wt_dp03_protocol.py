# -*- coding: utf-8 -*-
"""WT-DP03 水深/水压传感器 —— 纯协议层（零第三方依赖）

分层原则
--------
本文件 **不认识串口、不认识 HTTP、不认识 HTML、不认识 JSON**，只做三件事：

    1. 把串口收到的字节流切成一行行 ASCII 文本       -> LineFramer
    2. 把一行文本解析成「数据帧」或「指令响应」       -> parse_telemetry_text / parse_response
    3. 把要下发的 AT 指令拼成字节流（含 CRLF）        -> build_command 等

因此它既能被网页服务调用，也能被单元测试直接喂字节流，还能原样照抄到
ESP32-S3 上（C++ 版见 ../WtDp03.h|.cpp，和本文件用同一批测试向量对拍）。
`wt_dp03_link.py`（串口）与 `server.py`（网页）只是它的调用方。

厂家协议要点（《WT-DP03 产品规格书》）
------------------------------------
A. 上行数据：模块上电后 **自动、持续** 以 ASCII 文本发送，默认 115200 8N1，
   不需要主机发任何指令。一帧一行，逗号分隔，字段顺序固定但解析器按键名取值：

       Temperature:30.551,Pressure:101.39636 kPa,Deep:11.469 m\\r\\n

   Temperature 单位 °C，Pressure 单位 kPa，Deep 单位 m。字段名后面带单位，
   数值小数位数不固定（温度 3 位、压力 5 位、深度 3 位，但不要写死）。

B. 指令（发送时必须带回车换行；除 AT 外都要先 AT+CFG 进入配置模式）：

       AT               -> OK          测试
       AT+CFG           -> +CFG        进入配置模式（此后停止刷数据）
       AT+EXIT          -> +EXIT       退出配置模式（恢复刷数据）
       AT+RESET         -> 无          重启
       AT+INIT          -> +INIT       校准（把当前压力记为水面零点）
       AT+RRATE?        -> +RRATE=%d   问询输出周期，单位 ms
       AT+RRATE=%d      -> +RRATE=%d   设置输出周期，10~60000 ms
       AT+KFILT?        -> +KFILT=%.2f 问询 K 值滤波
       AT+KFILT=%.2f    -> +KFILT=%.2f 设置 K 值滤波，0~1.0，越接近 1 越稳但越慢

C. 派生量（本库加的，不改变原始数据）：传感器输出的是绝压，`Deep` 是它自己按
   上次校准点算的深度。水下机器人通常需要「相对本次下水点的深度」，所以本库
   另外算一个 rel_depth_m：

       rel_depth_m = (pressure_kpa - zero_kpa) * 1000 / (density * g)

   zero_kpa 默认取连上后的第一帧（auto_zero=True），也可以随时
   set_zero_here() 把当前点记成 0 m。density 默认 1025 kg/m^3（海水），
   淡水改 997。

移植到 ESP32-S3
---------------
本文件是唯一需要照抄的逻辑；串口收发换成 HardwareSerial 即可。对应关系：

    Python                          C++
    ------------------------------  -----------------------------------
    LineFramer.feed()               wtdp03::Device::feed()
    parse_telemetry_text()          wtdp03::parseTelemetry()
    parse_response()                wtdp03::parseResponse()
    build_command() / cmd_*()       wtdp03::buildCommand()
    WtDp03Device.feed()             wtdp03::Device::feed()
    WtDp03Device.set_zero_here()    wtdp03::Device::setZeroHere()
    ParseStats                      wtdp03::Stats

两边用 ../tools/test_vectors.txt 对拍，结果必须逐行一致（见 tests/test_protocol.py
与 ../tools/verify.ps1）。
"""

from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

__all__ = [
    # --- 常量 ---
    "BAUD_DEFAULT", "LINE_MAX", "RRATE_MIN", "RRATE_MAX",
    "KFILT_MIN", "KFILT_MAX", "GRAVITY", "DENSITY_SEA", "DENSITY_FRESH",
    "CMD_PING", "CMD_CFG", "CMD_EXIT", "CMD_RESET", "CMD_INIT",
    "CMD_RRATE_Q", "CMD_RRATE", "CMD_KFILT_Q", "CMD_KFILT",
    # --- 解析 / 组帧 ---
    "parse_telemetry_text", "parse_response", "build_command",
    "cmd_ping", "cmd_enter_config", "cmd_exit_config", "cmd_reset",
    "cmd_calibrate", "cmd_query_rate", "cmd_set_rate",
    "cmd_query_kfilt", "cmd_set_kfilt",
    # --- 结构 ---
    "TelemetryValues", "Telemetry", "Response", "RawLine", "ParseStats",
    "FeedResult", "LineFramer", "WtDp03Device",
]


# ==========================================================================
# 0. 协议常量
# ==========================================================================

BAUD_DEFAULT = 115200        # 规格书：默认波特率
LINE_MAX = 160               # 单行上限，超过说明串口在吐垃圾/波特率不对

RRATE_MIN = 10               # ms
RRATE_MAX = 60000            # ms
KFILT_MIN = 0.0
KFILT_MAX = 1.0

GRAVITY = 9.80665            # m/s^2
DENSITY_SEA = 1025.0         # kg/m^3 海水
DENSITY_FRESH = 997.0        # kg/m^3 淡水

CMD_PING = "AT"
CMD_CFG = "AT+CFG"
CMD_EXIT = "AT+EXIT"
CMD_RESET = "AT+RESET"
CMD_INIT = "AT+INIT"
CMD_RRATE_Q = "AT+RRATE?"
CMD_RRATE = "AT+RRATE"
CMD_KFILT_Q = "AT+KFILT?"
CMD_KFILT = "AT+KFILT"

# 一行里可能出现的字段名 -> 统一字段名。厂家只给 Temperature/Pressure/Deep，
# 别名是为了容忍固件微调（有的批次写成 Temp/Depth）。
_FIELD_ALIASES: Dict[str, str] = {
    "temperature": "temperature_c",
    "temp": "temperature_c",
    "pressure": "pressure_kpa",
    "press": "pressure_kpa",
    "deep": "depth_m",
    "depth": "depth_m",
}

_KNOWN_RESPONSES = {"OK", "CFG", "EXIT", "INIT", "RESET", "RRATE", "KFILT"}

# 取行首的数字：允许正负号 / 小数 / 科学计数法，单位（kPa、m、°C）忽略
_NUM_RE = re.compile(r"^[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")


# ==========================================================================
# 1. 数据结构
# ==========================================================================

@dataclass
class TelemetryValues:
    """从一行文本里解析出的三个工程量。"""
    temperature_c: float
    pressure_kpa: float
    depth_m: float


@dataclass
class Telemetry:
    """一帧有效数据（网页曲线的基本单位）。"""
    t_us: int
    seq: int
    temperature_c: float
    pressure_kpa: float
    depth_m: float
    rel_depth_m: Optional[float]
    dt_us: int
    line: str
    raw: bytes

    @property
    def pressure_pa(self) -> float:
        return self.pressure_kpa * 1000.0

    def to_wire(self) -> Dict[str, object]:
        """给前端的紧凑结构（前端只负责画，不做换算）。"""
        return {
            "t": self.t_us,
            "s": self.seq,
            "tc": round(self.temperature_c, 3),
            "p": round(self.pressure_kpa, 5),
            "d": round(self.depth_m, 3),
            "rel": (None if self.rel_depth_m is None
                    else round(self.rel_depth_m, 4)),
            "dt": self.dt_us,
            "line": self.line,
            "hex": self.raw.hex(" ").upper(),
        }


@dataclass
class Response:
    """一条指令响应（+CFG / +RRATE=1000 / OK ...）。"""
    t_us: int
    text: str                   # 去掉 CRLF 的原文
    kind: str                   # ok | cfg | exit | init | reset | rrate | kfilt | echo | other
    name: str                   # 规范名：OK/CFG/EXIT/INIT/RESET/RRATE/KFILT
    value: Optional[float] = None
    at: float = 0.0             # 墙钟时间（由服务端填，用于页面显示）

    @property
    def has_value(self) -> bool:
        return self.value is not None

    def int_value(self, default: int = 0) -> int:
        if self.value is None:
            return default
        try:
            return int(round(self.value))
        except (OverflowError, ValueError):
            return default

    def to_wire(self) -> Dict[str, object]:
        d: Dict[str, object] = {
            "t": self.t_us, "kind": self.kind, "name": self.name, "text": self.text,
        }
        if self.value is not None:
            d["value"] = self.value
        if self.at:
            d["at"] = self.at
        return d


@dataclass
class RawLine:
    """原始行监视器的一条记录（有效帧、响应、坏行都进）。"""
    t_us: int
    kind: str                   # telemetry | response | invalid | echo | empty
    text: str
    hex: str
    note: str = ""

    def to_wire(self) -> Dict[str, object]:
        return {"t": self.t_us, "kind": self.kind, "text": self.text,
                "hex": self.hex, "note": self.note}


@dataclass
class ParseStats:
    """解析统计（直接序列化给网页）。"""
    bytes_in: int = 0
    bytes_out: int = 0
    lines: int = 0              # 收到的完整行数（含坏行）
    frames: int = 0             # 三字段齐全的数据帧
    partial: int = 0            # 有字段名但缺字段的行
    invalid: int = 0            # 既不认识也不能解析的行
    debug: int = 0              # 固件自带的原始 ADC 调试行（不计入坏行）
    overflow: int = 0           # 超长行（>LINE_MAX）被丢弃的次数
    responses: int = 0
    last_dt_us: int = 0

    def clear(self) -> None:
        for name in self.__dataclass_fields__:  # type: ignore[attr-defined]
            setattr(self, name, 0)

    @property
    def errors(self) -> int:
        return self.partial + self.invalid + self.overflow

    def to_dict(self) -> Dict[str, int]:
        return {
            "bytesIn": self.bytes_in,
            "bytesOut": self.bytes_out,
            "lines": self.lines,
            "frames": self.frames,
            "partial": self.partial,
            "invalid": self.invalid,
            "debug": self.debug,
            "overflow": self.overflow,
            "responses": self.responses,
            "lastDtUs": self.last_dt_us,
            "errors": self.errors,
        }


@dataclass
class FeedResult:
    """一次 feed() 的产出。"""
    lines: List[RawLine] = field(default_factory=list)
    frames: List[Telemetry] = field(default_factory=list)
    responses: List[Response] = field(default_factory=list)

    def __bool__(self) -> bool:
        return bool(self.lines or self.frames or self.responses)


# ==========================================================================
# 2. 文本行 -> 工程量
# ==========================================================================

def _leading_float(text: str) -> Optional[float]:
    """取字符串开头的数字（忽略后面的单位）。"""
    m = _NUM_RE.match(text.strip())
    if not m:
        return None
    try:
        v = float(m.group(0))
    except ValueError:
        return None
    return v if math.isfinite(v) else None


def _extract_fields(text: str) -> Dict[str, float]:
    """把 `A:1,B:2 kPa` 拆成 {a:1,b:2}；不认识的键丢掉。"""
    out: Dict[str, float] = {}
    for token in text.split(","):
        key, sep, rest = token.partition(":")
        if not sep:
            continue
        std = _FIELD_ALIASES.get(key.strip().lower())
        if std is None:
            continue
        v = _leading_float(rest)
        if v is not None:
            out[std] = v
    return out


_DEBUG_LINE_RE = re.compile(r"^raw\s+pressure\s+adc", re.IGNORECASE)


def is_debug_line(text: str) -> bool:
    """真机固件会额外吐原始 ADC 调试行，例如：

        raw pressure ADC(D1)=6339056 , raw temp ADC(D2) = 8015856

    它既不是数据帧，也不是坏行（没有校验和的 ASCII 协议里它合法存在），
    所以单独计数、原样展示，不计入 partial/invalid。
    """
    return bool(_DEBUG_LINE_RE.match(text.strip()))


def parse_telemetry_text(text: str) -> Optional[TelemetryValues]:
    """解析一行数据。三个字段必须齐全，否则返回 None（交给 partial 计数）。

    与字段顺序、空格、单位、小数位无关，只认键名。
    """
    fields = _extract_fields(text)
    if len(fields) < 3:
        return None
    return TelemetryValues(
        temperature_c=fields["temperature_c"],
        pressure_kpa=fields["pressure_kpa"],
        depth_m=fields["depth_m"],
    )


def parse_response(text: str, t_us: int = 0) -> Optional[Response]:
    """解析一条指令响应；不是响应就返回 None。

    兼容规格书里的两种写法（固件实际会漏掉 '+' 或把 KFILT 回成 RRATE）：

        +RRATE=1000   RRATE=0.00   +KFILT=0.02   +CFG   OK
    """
    raw = text.strip()
    if not raw:
        return None
    upper = raw.upper()

    if upper == "OK":
        return Response(t_us=t_us, text=raw, kind="ok", name="OK")

    if upper.startswith("AT"):
        # 本机回显（有的串口工具开了本地回显）：不算模组响应
        return Response(t_us=t_us, text=raw, kind="echo", name="ECHO")

    body = raw[1:].strip() if raw.startswith("+") else raw
    if not body:
        return None

    name, sep, val = body.partition("=")
    name = name.strip().upper()
    value = _leading_float(val) if sep else None

    if name not in _KNOWN_RESPONSES:
        # 认不出的 '+' 应答也保留下来（固件升级可能加新应答），
        # 交给网页显示，不静默丢掉。
        if raw.startswith("+"):
            return Response(t_us=t_us, text=raw, kind="other", name=name, value=value)
        return None

    kind = {
        "OK": "ok", "CFG": "cfg", "EXIT": "exit", "INIT": "init",
        "RESET": "reset", "RRATE": "rrate", "KFILT": "kfilt",
    }[name]
    return Response(t_us=t_us, text=raw, kind=kind, name=name, value=value)


# ==========================================================================
# 3. 指令 -> 字节流
# ==========================================================================

def build_command(name: str, value: Optional[float] = None) -> bytes:
    """拼一条 AT 指令字节流（自动补 CRLF）。

    name 用不带参数的命令名：AT、AT+CFG、AT+RRATE?、AT+RRATE、AT+KFILT? ...
    带 '=' 时由 value 决定参数格式：
        AT+RRATE=1000        （整数 ms，10~60000）
        AT+KFILT=0.02        （两位小数，0~1.0）
    """
    cmd = name.strip().upper()
    if not cmd.startswith("AT"):
        raise ValueError(f"不是 AT 指令：{name!r}")

    if cmd in (CMD_RRATE_Q, CMD_KFILT_Q):
        if value is not None:
            raise ValueError(f"{cmd} 是问询指令，不需要参数")
        text = cmd
    elif cmd == CMD_RRATE:
        if value is None:
            raise ValueError(f"{cmd} 需要参数（10~{RRATE_MAX} ms）")
        ms = int(round(value))
        if not (RRATE_MIN <= ms <= RRATE_MAX):
            raise ValueError(f"RRATE 范围 {RRATE_MIN}~{RRATE_MAX} ms，收到 {value}")
        text = f"{cmd}={ms}"
    elif cmd == CMD_KFILT:
        if value is None:
            raise ValueError(f"{cmd} 需要参数（{KFILT_MIN}~{KFILT_MAX}）")
        k = float(value)
        if not (KFILT_MIN <= k <= KFILT_MAX):
            raise ValueError(f"KFILT 范围 {KFILT_MIN}~{KFILT_MAX}，收到 {value}")
        text = f"{cmd}={k:.2f}"
    elif cmd in (CMD_PING, CMD_CFG, CMD_EXIT, CMD_RESET, CMD_INIT):
        if value is not None:
            raise ValueError(f"{cmd} 不需要参数")
        text = cmd
    else:
        raise ValueError(f"未知指令：{name!r}")

    return (text + "\r\n").encode("ascii")


def cmd_ping() -> bytes:
    return build_command(CMD_PING)


def cmd_enter_config() -> bytes:
    return build_command(CMD_CFG)


def cmd_exit_config() -> bytes:
    return build_command(CMD_EXIT)


def cmd_reset() -> bytes:
    return build_command(CMD_RESET)


def cmd_calibrate() -> bytes:
    return build_command(CMD_INIT)


def cmd_query_rate() -> bytes:
    return build_command(CMD_RRATE_Q)


def cmd_set_rate(period_ms: int) -> bytes:
    return build_command(CMD_RRATE, float(period_ms))


def cmd_query_kfilt() -> bytes:
    return build_command(CMD_KFILT_Q)


def cmd_set_kfilt(k: float) -> bytes:
    return build_command(CMD_KFILT, float(k))


# ==========================================================================
# 4. 字节流 -> 文本行
# ==========================================================================

class LineFramer:
    """把字节流切成一行行原始字节（去掉 \\r；\\n 是分隔符）。

    抗错位：非 ASCII 噪声、超长行（波特率不对时常见）都不会让缓冲区无限长。
    没收到换行的一行不会吐出来 —— 这是有意的：半行数据不能当帧用。
    """

    def __init__(self, stats: Optional[ParseStats] = None,
                 max_len: int = LINE_MAX) -> None:
        self.stats = stats if stats is not None else ParseStats()
        self.max_len = max(8, int(max_len))
        self.buf = bytearray()
        self._dropping = False

    def reset(self) -> None:
        self.buf.clear()
        self._dropping = False

    def feed(self, data: bytes) -> List[bytes]:
        out: List[bytes] = []
        for b in data:
            if b == 0x0A:                       # '\n'
                if self._dropping:
                    self._dropping = False      # 丢掉的是超长行，到此为止
                    self.buf.clear()
                    continue
                line = bytes(self.buf).rstrip(b"\r")
                self.buf.clear()
                out.append(line)
                continue

            if self._dropping:
                continue

            self.buf.append(b)
            if len(self.buf) > self.max_len:
                # 一行太长：整行作废，一直丢到下一个 '\n'，避免缓冲区撑爆
                self.stats.overflow += 1
                self.buf.clear()
                self._dropping = True
        return out


# ==========================================================================
# 5. 设备：把「行解析 + 状态 + 统计」收进一个对象
# ==========================================================================

class WtDp03Device:
    """一个 WT-DP03 的「软件模型」。

    上层只需要：

        dev = WtDp03Device()
        res = dev.feed(serial_bytes, t_us)      # 喂收到的字节
        for f in res.frames: plot(f.depth_m)    # 画曲线

        dev.note_tx(cmd_set_rate(200))          # 记下发（更新配置态/统计）
        payload = cmd_set_rate(200)             # 再真正写到串口

    它自己不打开串口、不知道网页存在 —— 在 ESP32-S3 上就是把 feed() 换成
    Serial.available()/read()，其余逻辑一行不改。
    """

    def __init__(self, density: float = DENSITY_SEA,
                 auto_zero: bool = True) -> None:
        self.stats = ParseStats()
        self.framer = LineFramer(self.stats)

        self.density = float(density) if density > 0 else DENSITY_SEA
        self.auto_zero = bool(auto_zero)
        self.zero_kpa: Optional[float] = None

        self.seq = 0
        self.config_mode = False
        self.last_frame: Optional[Telemetry] = None
        self.last_response: Optional[Response] = None
        self.last_tx: bytes = b""
        self._last_t_us = 0

    # ------------------------------ 配置 ------------------------------
    def configure(self, density: Optional[float] = None,
                  auto_zero: Optional[bool] = None) -> None:
        if density is not None and density > 0:
            self.density = float(density)
        if auto_zero is not None:
            self.auto_zero = bool(auto_zero)

    def set_zero_here(self) -> bool:
        """把最近一帧的压力记成水面零点（0 m）。"""
        if self.last_frame is None:
            return False
        self.zero_kpa = self.last_frame.pressure_kpa
        return True

    def clear_zero(self) -> None:
        self.zero_kpa = None

    def set_zero_kpa(self, kpa: Optional[float]) -> None:
        self.zero_kpa = None if kpa is None else float(kpa)

    def _rel_depth(self, pressure_kpa: float) -> Optional[float]:
        if self.auto_zero and self.zero_kpa is None:
            self.zero_kpa = pressure_kpa
        if self.zero_kpa is None:
            return None
        return (pressure_kpa - self.zero_kpa) * 1000.0 / (self.density * GRAVITY)

    # ------------------------------ 下行 ------------------------------
    def note_tx(self, payload: bytes) -> None:
        """记一笔下发（只更新统计和配置态，不碰串口）。"""
        self.last_tx = bytes(payload)
        self.stats.bytes_out += len(payload)
        text = payload.decode("ascii", "ignore").strip().upper()
        if text == CMD_CFG:
            self.config_mode = True
        elif text in (CMD_EXIT, CMD_RESET):
            self.config_mode = False

    # ------------------------------ 上行 ------------------------------
    def feed(self, data: bytes, t_us: int) -> FeedResult:
        res = FeedResult()
        self.stats.bytes_in += len(data)

        for raw in self.framer.feed(data):
            self.stats.lines += 1
            text = raw.decode("ascii", "replace").strip()
            hexstr = raw.hex(" ").upper()

            if not text:
                res.lines.append(RawLine(t_us, "empty", "", hexstr))
                continue

            resp = parse_response(text, t_us)
            if resp is not None:
                if resp.kind == "echo":
                    res.lines.append(RawLine(t_us, "echo", text, hexstr, "本机回显"))
                    continue
                self.stats.responses += 1
                self.last_response = resp
                if resp.kind == "cfg":
                    self.config_mode = True
                elif resp.kind in ("exit", "reset"):
                    self.config_mode = False
                note = {"cfg": "进入配置模式", "exit": "退出配置模式",
                        "init": "校准完成", "ok": "测试通过",
                        "reset": "已重启"}.get(resp.kind, "指令响应")
                res.lines.append(RawLine(t_us, "response", text, hexstr, note))
                res.responses.append(resp)
                continue

            if is_debug_line(text):
                self.stats.debug += 1
                res.lines.append(RawLine(t_us, "debug", text, hexstr,
                                         "固件原始ADC"))
                continue

            values = parse_telemetry_text(text)
            if values is None:
                # 有字段名但缺字段 -> partial；完全认不出 -> invalid
                if _extract_fields(text):
                    self.stats.partial += 1
                    note = "字段不全"
                else:
                    self.stats.invalid += 1
                    note = "无法解析"
                res.lines.append(RawLine(t_us, "invalid", text, hexstr, note))
                continue

            dt = t_us - self._last_t_us if self._last_t_us else 0
            self._last_t_us = t_us
            self.stats.last_dt_us = dt
            self.stats.frames += 1
            self.seq += 1

            frame = Telemetry(
                t_us=t_us,
                seq=self.seq,
                temperature_c=values.temperature_c,
                pressure_kpa=values.pressure_kpa,
                depth_m=values.depth_m,
                rel_depth_m=self._rel_depth(values.pressure_kpa),
                dt_us=dt,
                line=text,
                raw=raw,
            )
            self.last_frame = frame
            res.frames.append(frame)
            res.lines.append(RawLine(t_us, "telemetry", text, hexstr, f"#{frame.seq}"))
        return res

    # ------------------------------ 状态 ------------------------------
    def reset_stats(self) -> None:
        self.stats.clear()

    def snapshot(self) -> Dict[str, object]:
        snap: Dict[str, object] = {
            "config": {
                "density": round(self.density, 1),
                "autoZero": self.auto_zero,
                "zeroKpa": (None if self.zero_kpa is None
                            else round(self.zero_kpa, 5)),
                "configMode": self.config_mode,
            },
            "lastTx": self.last_tx.decode("ascii", "replace").strip(),
            "stats": self.stats.to_dict(),
        }
        if self.last_frame is not None:
            snap["lastFrame"] = self.last_frame.to_wire()
        if self.last_response is not None:
            snap["lastResponse"] = self.last_response.to_wire()
        return snap
