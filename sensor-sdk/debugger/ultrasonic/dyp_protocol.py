# -*- coding: utf-8 -*-
"""DYP-L08-V3.0 超声波测距模组 —— 纯协议层（零第三方依赖）

分层原则（和 yabo_ImuSerial 的 imu_protocol.py 完全一致）
--------------------------------------------------------
本文件 **不认识串口、不认识 HTTP、不认识 HTML、不认识 JSON**。它只做三件事：

    1. 把字节流解析成「帧」         -> UartFrameDecoder / ModbusDecoder
    2. 把帧里的数值算成工程量        -> DypDevice / DistanceTracker
    3. 把要下发给模组的指令拼成字节流  -> build_read_register() 等

所以它可以被原样搬到 ESP32-S3 上（C++ 版见 ../DypL08.h|.cpp，用同一批测试向量对拍），
也可以被单元测试直接喂字节流验证。`dyp_link.py`（串口）和 `server.py`（网页）只是它的调用方。

厂家协议要点（《产品规格书 V1.3》第三章）
--------------------------------------------------------
A. UART 受控输出（型号 …TW，TTL 5V，115200 8N1）
   模组平时不发数据；RX 脚收到一个低脉冲后测距一次，TX 吐出 4 字节定长帧：

       0xFF | Data_H | Data_L | SUM           SUM = (0xFF + Data_H + Data_L) & 0xFF
       距离(mm) = Data_H * 256 + Data_L

   例：FF 01 10 10 -> 0x0110 = 272mm。触发周期必须 > 33ms；超过 5s 不触发则休眠。

B. Modbus-RTU（型号 …4W，RS485；UART 款的部分寄存器同样可写）
   主机读：addr 03 reg_H reg_L cnt_H cnt_L crc_L crc_H
   从机答：addr 03 byte_count data... crc
   主机写：addr 06 reg_H reg_L val_H val_L crc_L crc_H（从机原样回显）
   CRC-16/MODBUS（多项式 0xA001 反向，初值 0xFFFF，无最终异或）
   寄存器与数值一律高字节在前。

   0x0100 处理值(mm)      0x0101 实时值(mm, 有符号)   0x0123~0x0125 回波1~3距离(mm)
   0x0126~0x0128 回波1~3幅值(mV)                     0x0200 从机地址
   0x0201 波特率码        0x0207 输出格式            0x0208 角度等级(1~4)
   0x021F 测距量程(mm)    0x023C 写 1 休眠

与 Arduino 库 `../DypL08.h|.cpp` 的对应关系（迁移用）
--------------------------------------------------------------
    Python                          C++（ESP32-S3 上运行）
    ------------------------------  -------------------------------------
    UartFrameDecoder.feed_byte()    dyp::UartDecoder::push()
    ModbusDecoder.feed_byte()       dyp::ModbusDecoder::push()
    DypDevice.feed()                dyp::Device::feed()
    DypDevice.note_tx()             dyp::Device::noteTx()
    DypDevice.make_read()           dyp::Device::buildRead()
    DypDevice.make_write()          dyp::Device::buildWrite()
    DistanceTracker.update()        dyp::DistanceTracker::update()
    classify_distance()             dyp::classifyDistance()
    crc16_modbus()                  dyp::crc16Modbus()
    uart_checksum()                 dyp::uartChecksumOf()

两边用同一份测试向量（../tools/test_vectors.txt）对拍，结果必须逐帧一致 ——
见 tests/test_protocol.py 与 ../tools/verify.ps1。

移植到 ESP32-S3 时，本文件是唯一需要照抄的逻辑；串口收发换成 HardwareSerial 即可。
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

__all__ = [
    # --- 常量 ---
    "UART_HEADER", "UART_FRAME_LEN", "MODBUS_FUNC_READ", "MODBUS_FUNC_WRITE",
    "MODBUS_MAX_FRAME", "MODBUS_IDLE_US",
    "REG_PROCESSED", "REG_REALTIME", "REG_ECHO1", "REG_ECHO_AMP1",
    "REG_ECHO2", "REG_ECHO_AMP2", "REG_ECHO3", "REG_ECHO_AMP3",
    "REG_ADDRESS", "REG_BAUD", "REG_OUTPUT_FORMAT", "REG_ANGLE_LEVEL",
    "REG_RANGE", "REG_SLEEP", "REG_NAMES", "BAUD_CODES", "POLL_PROFILES",
    "MIN_TRIGGER_PERIOD_US",
    # --- 校验 / 组帧 ---
    "uart_checksum", "crc16_modbus", "build_uart_frame",
    "build_read_register", "build_write_register", "decode_modbus_request",
    # --- 结构 ---
    "UartFrame", "ModbusResponse", "Sample", "Validity", "ParseStats",
    "FeedResult", "TrackerState",
    # --- 解析 / 处理 ---
    "UartFrameDecoder", "ModbusDecoder", "DistanceTracker", "DypDevice",
    "classify_distance", "profile_min_period_us", "s16", "u16",
]


# ==========================================================================
# 0. 协议常量
# ==========================================================================

UART_HEADER = 0xFF          # 帧头固定 0xFF
UART_FRAME_LEN = 4          # 帧头 + Data_H + Data_L + SUM

# 触发周期：规格书「必须大于 33ms（115200bps）」
MIN_TRIGGER_PERIOD_US = 33_000

MODBUS_FUNC_READ = 0x03
MODBUS_FUNC_WRITE = 0x06
MODBUS_MAX_FRAME = 260      # 255 字节数据 + 5
MODBUS_IDLE_US = 20_000     # 两包之间超过这个间隔就认为上一包残了

REG_PROCESSED = 0x0100      # 处理值  u16 mm
REG_REALTIME = 0x0101       # 实时值  s16 mm
REG_ECHO1 = 0x0123          # 回波 1 距离 u16 mm
REG_ECHO_AMP1 = 0x0126      # 回波 1 幅值 u16 mV
REG_ECHO2 = 0x0124
REG_ECHO_AMP2 = 0x0127
REG_ECHO3 = 0x0125
REG_ECHO_AMP3 = 0x0128
REG_ADDRESS = 0x0200        # 从机地址  1~0xFE，0xFF 广播
REG_BAUD = 0x0201           # 波特率码 0x02~0x09
REG_OUTPUT_FORMAT = 0x0207  # 0=常规协议  1=定制协议(3 回波+3 幅值)
REG_ANGLE_LEVEL = 0x0208    # 角度等级 1~4（默认 4）
REG_RANGE = 0x021F          # 测距量程 mm，默认 10000，范围 300~15000
REG_SLEEP = 0x023C          # 写 1 立即休眠（仅 UART 受控有效）

REG_NAMES: Dict[int, str] = {
    REG_PROCESSED: "处理值",
    REG_REALTIME: "实时值",
    REG_ECHO1: "回波1距离",
    REG_ECHO2: "回波2距离",
    REG_ECHO3: "回波3距离",
    REG_ECHO_AMP1: "回波1幅值",
    REG_ECHO_AMP2: "回波2幅值",
    REG_ECHO_AMP3: "回波3幅值",
    REG_ADDRESS: "从机地址",
    REG_BAUD: "波特率",
    REG_OUTPUT_FORMAT: "输出格式",
    REG_ANGLE_LEVEL: "角度等级",
    REG_RANGE: "测距量程",
    REG_SLEEP: "休眠",
}

# 寄存器 0x0201 的取值 -> 实际波特率
BAUD_CODES: Dict[int, int] = {
    0x02: 4800, 0x03: 9600, 0x04: 14400, 0x05: 19200,
    0x06: 38400, 0x07: 57600, 0x08: 76800, 0x09: 115200,
}

# 轮询方案：一次请求 = 一次测距，所以「读几个寄存器」决定了每帧能拿到多少信息。
# 注意 0x0123~0x0128 正好连续，可以一次读 6 个寄存器。
POLL_PROFILES: Dict[str, Dict[str, object]] = {
    "realtime": {
        "label": "实时值 0x0101（20ms，最快）",
        "reg": REG_REALTIME, "count": 1, "min_period_us": 33_000,
    },
    "processed": {
        "label": "处理值 0x0100（135ms，滤波后）",
        "reg": REG_PROCESSED, "count": 1, "min_period_us": 150_000,
    },
    "echoes": {
        "label": "回波全套 0x0123+6（3 距离 + 3 幅值）",
        "reg": REG_ECHO1, "count": 6, "min_period_us": 40_000,
    },
}

# 寄存器与数值都是高字节在前（大端）


def u16(hi: int, lo: int) -> int:
    return ((hi & 0xFF) << 8) | (lo & 0xFF)


def s16(v: int) -> int:
    """把 16 位无符号数解释成有符号数（0x0101 实时值可能为负）。"""
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def profile_min_period_us(profile: str) -> int:
    spec = POLL_PROFILES.get(profile)
    if not spec:
        return MIN_TRIGGER_PERIOD_US
    return int(spec["min_period_us"])  # type: ignore[arg-type]


# ==========================================================================
# 1. 校验 / 组帧
# ==========================================================================

def uart_checksum(data_h: int, data_l: int) -> int:
    """(帧头 + Data_H + Data_L) & 0xFF。"""
    return (UART_HEADER + (data_h & 0xFF) + (data_l & 0xFF)) & 0xFF


def build_uart_frame(distance_mm: int) -> bytes:
    """按 UART 受控协议组一帧（供模拟器/自测用，真机方向是模组 -> 主机）。"""
    d = max(0, min(0xFFFF, int(distance_mm)))
    hi, lo = (d >> 8) & 0xFF, d & 0xFF
    return bytes((UART_HEADER, hi, lo, uart_checksum(hi, lo)))


def crc16_modbus(data: bytes) -> int:
    """CRC-16/MODBUS：初值 0xFFFF，多项式 0xA001（反向），无最终异或。

    故意用逐位算法而不是查表：8 字节的帧用不着优化，逐位版本更容易和 C 版逐行对照。
    """
    crc = 0xFFFF
    for b in data:
        crc ^= b & 0xFF
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def _with_crc(body: bytes) -> bytes:
    # Modbus 的 CRC 在线上是低字节在前
    crc = crc16_modbus(body)
    return body + bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def build_read_register(addr: int, reg: int, count: int = 1) -> bytes:
    return _with_crc(bytes((
        addr & 0xFF, MODBUS_FUNC_READ,
        (reg >> 8) & 0xFF, reg & 0xFF,
        (count >> 8) & 0xFF, count & 0xFF,
    )))


def build_write_register(addr: int, reg: int, value: int) -> bytes:
    v = value & 0xFFFF
    return _with_crc(bytes((
        addr & 0xFF, MODBUS_FUNC_WRITE,
        (reg >> 8) & 0xFF, reg & 0xFF,
        (v >> 8) & 0xFF, v & 0xFF,
    )))


@dataclass
class ModbusRequest:
    """主机发出的请求（解析出来给模拟器/调试面板用）。"""
    addr: int
    func: int
    reg: int
    count: int          # 0x03 时为寄存器数量
    value: int          # 0x06 时为写入值


def decode_modbus_request(raw: bytes) -> Optional[ModbusRequest]:
    """把主机的 0x03/0x06 请求解出来；CRC 不对返回 None。"""
    if len(raw) < 8 or len(raw) > MODBUS_MAX_FRAME:
        return None
    if raw[-2] | (raw[-1] << 8) != crc16_modbus(raw[:-2]):
        return None
    addr, func = raw[0], raw[1]
    reg = u16(raw[2], raw[3])
    if func == MODBUS_FUNC_READ:
        return ModbusRequest(addr, func, reg, u16(raw[4], raw[5]), 0)
    if func == MODBUS_FUNC_WRITE:
        return ModbusRequest(addr, func, reg, 1, u16(raw[4], raw[5]))
    return None


# ==========================================================================
# 2. 数据结构
# ==========================================================================

class Validity:
    """距离值的有效性分类（数值直接进 JSON，方便前端判色）。"""
    OK = 0
    NO_ECHO = 1          # 距离 0：没有回波 / 超出量程
    BLIND = 2            # 落在盲区内（≤5cm 或 ≤8cm）
    OVER_RANGE = 3       # 超过设定量程
    NEGATIVE = 4         # 有符号实时值为负（模组报错）
    NAMES = {
        0: "有效", 1: "无回波", 2: "盲区", 3: "超量程", 4: "非法",
    }


def classify_distance(distance_mm: int, range_mm: int = 10000,
                      blind_mm: int = 50) -> int:
    if distance_mm < 0:
        return Validity.NEGATIVE
    if distance_mm == 0:
        return Validity.NO_ECHO
    if distance_mm <= blind_mm:
        return Validity.BLIND
    if range_mm > 0 and distance_mm > range_mm:
        return Validity.OVER_RANGE
    return Validity.OK


@dataclass
class UartFrame:
    """一帧 UART 受控输出（4 字节定长）。"""
    raw: bytes
    distance_mm: int
    checksum: int
    checksum_calc: int
    t_us: int

    @property
    def data_h(self) -> int:
        return self.raw[1]

    @property
    def data_l(self) -> int:
        return self.raw[2]

    @property
    def hex(self) -> str:
        return self.raw.hex(" ").upper()


@dataclass
class ModbusResponse:
    """一个 Modbus 响应（读/写/异常）。"""
    raw: bytes
    addr: int
    func: int
    t_us: int
    registers: Tuple[int, ...] = ()
    value: Optional[int] = None
    exception_code: Optional[int] = None
    byte_count: int = 0

    @property
    def is_exception(self) -> bool:
        return bool(self.func & 0x80)

    @property
    def kind(self) -> str:
        if self.is_exception:
            return "exception"
        return "read" if self.func == MODBUS_FUNC_READ else "write"

    @property
    def hex(self) -> str:
        return self.raw.hex(" ").upper()

    def signed(self, index: int) -> int:
        return s16(self.registers[index])


@dataclass
class ParseStats:
    """解析统计（直接序列化给网页）。"""
    bytes_in: int = 0
    bytes_out: int = 0
    uart_frames: int = 0
    uart_checksum_err: int = 0
    uart_resync_bytes: int = 0
    modbus_responses: int = 0
    modbus_crc_err: int = 0
    modbus_exceptions: int = 0
    modbus_timeouts: int = 0
    modbus_unmatched: int = 0
    modbus_latency_us: int = 0
    samples: int = 0
    invalid_samples: int = 0
    last_dt_us: int = 0

    def clear(self) -> None:
        """就地清零（解码器和设备共享同一个实例，不能换对象）。"""
        for name in self.__dataclass_fields__:  # type: ignore[attr-defined]
            setattr(self, name, 0)

    def clear_uart(self) -> None:
        self.uart_frames = 0
        self.uart_checksum_err = 0
        self.uart_resync_bytes = 0

    def clear_modbus(self) -> None:
        self.modbus_responses = 0
        self.modbus_crc_err = 0
        self.modbus_exceptions = 0
        self.modbus_timeouts = 0
        self.modbus_unmatched = 0
        self.modbus_latency_us = 0

    @property
    def frames(self) -> int:
        return self.uart_frames + self.modbus_responses

    @property
    def errors(self) -> int:
        return (self.uart_checksum_err + self.modbus_crc_err
                + self.modbus_timeouts)

    def to_dict(self) -> Dict[str, int]:
        return {
            "bytesIn": self.bytes_in,
            "bytesOut": self.bytes_out,
            "frames": self.frames,
            "uartFrames": self.uart_frames,
            "uartChkErr": self.uart_checksum_err,
            "uartResync": self.uart_resync_bytes,
            "modbusResp": self.modbus_responses,
            "modbusCrcErr": self.modbus_crc_err,
            "modbusExc": self.modbus_exceptions,
            "modbusTimeout": self.modbus_timeouts,
            "modbusUnmatched": self.modbus_unmatched,
            "latencyUs": self.modbus_latency_us,
            "samples": self.samples,
            "invalid": self.invalid_samples,
            "lastDtUs": self.last_dt_us,
        }


@dataclass
class TrackerState:
    filtered_mm: float = 0.0
    min_mm: int = 0
    max_mm: int = 0
    mean_mm: float = 0.0
    count: int = 0
    outlier: bool = False
    alarm: bool = False


@dataclass
class Sample:
    """一次测距结果，网页曲线的基本单位。"""
    t_us: int
    seq: int
    distance_mm: int
    source: str                       # "uart" | "modbus"
    register: Optional[int] = None    # 来自哪个寄存器（UART 为 None）
    valid: int = Validity.OK
    echoes_mm: Tuple[int, ...] = ()
    amps_mv: Tuple[int, ...] = ()
    raw: bytes = b""
    dt_us: int = 0
    tracker: TrackerState = field(default_factory=TrackerState)

    @property
    def distance_cm(self) -> float:
        return self.distance_mm / 10.0

    @property
    def distance_m(self) -> float:
        return self.distance_mm / 1000.0

    @property
    def valid_name(self) -> str:
        return Validity.NAMES.get(self.valid, "?")

    def to_wire(self) -> Dict[str, object]:
        """给前端的紧凑结构（前端只负责画图，不做任何换算）。"""
        d: Dict[str, object] = {
            "t": self.t_us,
            "s": self.seq,
            "d": self.distance_mm,
            "cm": round(self.distance_cm, 1),
            "m": round(self.distance_m, 3),
            "v": self.valid,
            "src": self.source,
            "dt": self.dt_us,
            "raw": self.raw.hex(" ").upper(),
            "f": round(self.tracker.filtered_mm, 1),
            "mn": self.tracker.min_mm,
            "mx": self.tracker.max_mm,
            "avg": round(self.tracker.mean_mm, 1),
            "out": 1 if self.tracker.outlier else 0,
            "alarm": 1 if self.tracker.alarm else 0,
        }
        if self.register is not None:
            d["reg"] = self.register
        if self.echoes_mm:
            d["e"] = list(self.echoes_mm)
        if self.amps_mv:
            d["a"] = list(self.amps_mv)
        return d


@dataclass
class FeedResult:
    frames: List[UartFrame] = field(default_factory=list)
    responses: List[ModbusResponse] = field(default_factory=list)
    samples: List[Sample] = field(default_factory=list)

    def __bool__(self) -> bool:
        return bool(self.frames or self.responses or self.samples)


# ==========================================================================
# 3. 解码器
# ==========================================================================

class UartFrameDecoder:
    """UART 4 字节定长帧的流式解码器（抗错位、抗残帧）。

    状态就是一个 ≤4 字节的窗口：
      - 首字节不是 0xFF 就丢掉，直到对齐帧头；
      - 凑满 4 字节后校验 SUM，过了就出帧；
      - 不过就丢掉这一帧的帧头，从下一个字节重新找 0xFF —— 这样
        「数据里正好有 0xFF」不会把后面的真帧一起扔了。
    """

    def __init__(self, stats: Optional[ParseStats] = None) -> None:
        self.stats = stats if stats is not None else ParseStats()
        self.buf = bytearray()
        self._bad_run = False

    def reset(self) -> None:
        self.buf.clear()
        self._bad_run = False

    def feed_byte(self, b: int, t_us: int) -> Optional[UartFrame]:
        self.buf.append(b & 0xFF)

        while len(self.buf) >= UART_FRAME_LEN:
            if self.buf[0] != UART_HEADER:
                del self.buf[0]
                self.stats.uart_resync_bytes += 1
                continue

            hi, lo, got = self.buf[1], self.buf[2], self.buf[3]
            calc = uart_checksum(hi, lo)
            if got == calc:
                raw = bytes(self.buf[:UART_FRAME_LEN])
                del self.buf[:UART_FRAME_LEN]
                self.stats.uart_frames += 1
                self._bad_run = False
                return UartFrame(
                    raw=raw,
                    distance_mm=u16(hi, lo),
                    checksum=got,
                    checksum_calc=calc,
                    t_us=t_us,
                )

            # 校验失败：可能是帧内数据的 0xFF 被当成帧头了，滑一字节重来。
            # 一坏帧会在滑动过程中失败好几次，所以只记第一次 —— 否则用户看到
            # 「校验错 14」会以为坏了 14 帧。
            if not self._bad_run:
                self.stats.uart_checksum_err += 1
                self._bad_run = True
            del self.buf[0]
            self.stats.uart_resync_bytes += 1
        return None

    def feed(self, data: bytes, t_us: int) -> List[UartFrame]:
        out: List[UartFrame] = []
        for b in data:
            f = self.feed_byte(b, t_us)
            if f is not None:
                out.append(f)
        return out


class ModbusDecoder:
    """Modbus-RTU 响应流的增量解码器。

    长度靠功能码推：
        0x03     -> 5 + byte_count
        0x06     -> 8（回显）
        0x8x     -> 5（异常）
    两包之间静默超过 MODBUS_IDLE_US 就丢弃残包（否则一个坏字节会把后面
    所有帧的长度判断都带偏）。
    """

    def __init__(self, stats: Optional[ParseStats] = None) -> None:
        self.stats = stats if stats is not None else ParseStats()
        self.buf = bytearray()
        self._last_us = 0
        self._bad_run = False

    def reset(self) -> None:
        self.buf.clear()
        self._last_us = 0
        self._bad_run = False

    def _bad(self) -> None:
        """一包坏数据在滑动重试时会被判坏很多次，只记第一次。"""
        if not self._bad_run:
            self.stats.modbus_crc_err += 1
            self._bad_run = True

    def feed_byte(self, b: int, t_us: int) -> Optional[ModbusResponse]:
        if self._last_us and t_us - self._last_us > MODBUS_IDLE_US and self.buf:
            self._bad()                          # 残包
            self.buf.clear()
        self._last_us = t_us
        self.buf.append(b & 0xFF)

        while len(self.buf) >= 2:
            func = self.buf[1]
            if func & 0x80:
                need = 5
            elif func == MODBUS_FUNC_READ:
                if len(self.buf) < 3:
                    return None
                need = 5 + self.buf[2]
            elif func == MODBUS_FUNC_WRITE:
                need = 8
            else:
                # 认不出的功能码：这个字节肯定不是帧头
                del self.buf[0]
                self._bad()
                continue

            if need > MODBUS_MAX_FRAME:
                del self.buf[0]
                self._bad()
                continue
            if len(self.buf) < need:
                return None

            cand = bytes(self.buf[:need])
            if crc16_modbus(cand[:-2]) != (cand[-2] | (cand[-1] << 8)):
                del self.buf[0]
                self._bad()
                continue

            del self.buf[:need]
            self._bad_run = False
            return self._parse(cand, t_us)
        return None

    def _parse(self, raw: bytes, t_us: int) -> ModbusResponse:
        addr, func = raw[0], raw[1]
        self.stats.modbus_responses += 1

        if func & 0x80:
            self.stats.modbus_exceptions += 1
            return ModbusResponse(raw=raw, addr=addr, func=func, t_us=t_us,
                                  exception_code=raw[2], byte_count=0)

        if func == MODBUS_FUNC_READ:
            n = raw[2]
            regs: List[int] = []
            for i in range(n // 2):
                regs.append(u16(raw[3 + i * 2], raw[4 + i * 2]))
            return ModbusResponse(raw=raw, addr=addr, func=func, t_us=t_us,
                                  registers=tuple(regs), byte_count=n)

        value = u16(raw[4], raw[5])
        return ModbusResponse(raw=raw, addr=addr, func=func, t_us=t_us,
                              value=value, byte_count=2)

    def feed(self, data: bytes, t_us: int) -> List[ModbusResponse]:
        out: List[ModbusResponse] = []
        for b in data:
            r = self.feed_byte(b, t_us)
            if r is not None:
                out.append(r)
        return out


# ==========================================================================
# 4. 信号处理：中值 + 指数平滑 + 滑窗极值 + 阈值报警
# ==========================================================================

class DistanceTracker:
    """把原始距离整理成「能给上层用」的量。

    纯算术、无 I/O，所以和设备驱动一起搬到 ESP32-S3 毫无负担。
        median：窗口 3/5 的中值，干掉单点跳变（气泡、鱼、水面反射都会跳）
        ema   ：一阶低通，alpha=1 表示关（默认关，先让用户看到真实数据）
        window：最近 1s 的 min/max/mean，用来判断「最近是不是在靠近障碍」
        alarm ：低于阈值即报警，回滞避免在阈值上抖
    """

    def __init__(self, median: int = 3, ema_alpha: float = 1.0,
                 window_us: int = 1_000_000, threshold_mm: int = 0,
                 hysteresis_mm: int = 10) -> None:
        self.median_size = max(1, int(median))
        self.ema_alpha = max(0.01, min(1.0, float(ema_alpha)))
        self.window_us = int(window_us)
        self.threshold_mm = int(threshold_mm)
        self.hysteresis_mm = max(0, int(hysteresis_mm))
        self.reset()

    def configure(self, **kw) -> None:
        if "median" in kw:
            self.median_size = max(1, int(kw["median"]))
            while len(self._med) > self.median_size:
                self._med.pop(0)
        if "ema_alpha" in kw:
            self.ema_alpha = max(0.01, min(1.0, float(kw["ema_alpha"])))
        if "window_us" in kw:
            self.window_us = int(kw["window_us"])
        if "threshold_mm" in kw:
            self.threshold_mm = int(kw["threshold_mm"])
        if "hysteresis_mm" in kw:
            self.hysteresis_mm = max(0, int(kw["hysteresis_mm"]))

    def reset(self) -> None:
        self._med: List[int] = []
        self._ema: Optional[float] = None
        self._win: List[Tuple[int, float]] = []
        self._alarm = False
        self.last_filtered_mm = 0.0

    def update(self, distance_mm: int, t_us: int) -> TrackerState:
        self._med.append(int(distance_mm))
        while len(self._med) > self.median_size:
            self._med.pop(0)

        ordered = sorted(self._med)
        med = ordered[len(ordered) // 2]

        if self._ema is None:
            self._ema = float(med)
        else:
            self._ema += (med - self._ema) * self.ema_alpha
        filt = self._ema
        self.last_filtered_mm = filt

        self._win.append((t_us, filt))
        floor = t_us - self.window_us
        while self._win and self._win[0][0] < floor:
            self._win.pop(0)

        vals = [v for _, v in self._win]
        mn = int(min(vals)) if vals else int(filt)
        mx = int(max(vals)) if vals else int(filt)
        mean = (sum(vals) / len(vals)) if vals else filt

        if self.threshold_mm > 0:
            if filt <= self.threshold_mm:
                self._alarm = True
            elif filt > self.threshold_mm + self.hysteresis_mm:
                self._alarm = False

        return TrackerState(
            filtered_mm=filt, min_mm=mn, max_mm=mx, mean_mm=mean,
            count=len(vals), alarm=self._alarm,
        )


# ==========================================================================
# 5. 设备：把两条协议收进同一个对象
# ==========================================================================

class DypDevice:
    """一个超声波模组的「软件模型」。

    上层只需要：
        dev = DypDevice()
        dev.note_tx(dev.make_poll("realtime"), t_us)   # 记下发（做响应配对/统计）
        res = dev.feed(bytes_from_serial, t_us)        # 喂收到的字节
        for s in res.samples: plot(s.distance_mm)

    它自己不打开串口、不知道网页存在 —— 在 ESP32-S3 上就是把 feed() 换成
    Serial.available()/read()，其余逻辑一行不改。
    """

    def __init__(self, addr: int = 1, range_mm: int = 10000,
                 blind_mm: int = 50, profile: str = "realtime",
                 median: int = 3, ema_alpha: float = 1.0,
                 threshold_mm: int = 0, protocol: str = "both") -> None:
        self.stats = ParseStats()
        self.uart = UartFrameDecoder(self.stats)
        self.modbus = ModbusDecoder(self.stats)

        # 只喂当前协议的解码器。两种协议的字节混着喂会让「校验错」计数器
        # 把另一种协议的正常字节也算进去（Modbus 响应里几乎必然出现 0xFF，
        # 会被 UART 解码器当帧头试一下），统计就不可信了。
        self.protocol = protocol if protocol in ("uart", "modbus", "both") else "both"

        self.addr = addr & 0xFF
        self.range_mm = int(range_mm)
        self.blind_mm = int(blind_mm)
        self.profile = profile if profile in POLL_PROFILES else "realtime"
        self.tracker = DistanceTracker(
            median=median, ema_alpha=ema_alpha, threshold_mm=threshold_mm,
        )

        self.seq = 0
        self._last_sample_us = 0
        self._pending: Optional[ModbusRequest] = None
        self._pending_t_us = 0
        self._pending_manual = False
        self.last_sample: Optional[Sample] = None
        self.last_uart: Optional[UartFrame] = None
        self.last_response: Optional[ModbusResponse] = None
        self._last_response_reg = 0
        self.last_registers: Tuple[int, int, Tuple[int, ...]] = (0, 0, ())

    # ------------------------------ 配置 ------------------------------
    def set_protocol(self, protocol: str) -> None:
        if protocol not in ("uart", "modbus", "both"):
            return
        if protocol != self.protocol:
            self.protocol = protocol
            self.uart.reset()
            self.modbus.reset()
            # 换协议等于开一局新会话：另一种协议的计数器留着只会让人以为
            # 传感器在报错（比如 Modbus 字节被 UART 解码器当成坏帧）。
            if protocol == "uart":
                self.stats.clear_modbus()
                self.last_response = None
                self.last_registers = (0, 0, ())
            elif protocol == "modbus":
                self.stats.clear_uart()
                self.last_uart = None

    def configure(self, **kw) -> Dict[str, object]:
        if "addr" in kw:
            self.addr = int(kw["addr"]) & 0xFF
        if "range_mm" in kw:
            self.range_mm = int(kw["range_mm"])
        if "blind_mm" in kw:
            self.blind_mm = int(kw["blind_mm"])
        if "profile" in kw:
            p = str(kw["profile"])
            if p in POLL_PROFILES:
                self.profile = p
        self.tracker.configure(**{
            k: kw[k] for k in ("median", "ema_alpha", "threshold_mm")
            if k in kw
        })
        return self.config_dict()

    def config_dict(self) -> Dict[str, object]:
        return {
            "addr": self.addr,
            "rangeMm": self.range_mm,
            "blindMm": self.blind_mm,
            "profile": self.profile,
            "protocol": self.protocol,
            "median": self.tracker.median_size,
            "emaAlpha": round(self.tracker.ema_alpha, 3),
            "thresholdMm": self.tracker.threshold_mm,
        }

    # ------------------------------ 下行 ------------------------------
    def make_poll(self, profile: Optional[str] = None) -> bytes:
        p = profile if profile and profile in POLL_PROFILES else self.profile
        spec = POLL_PROFILES[p]
        return build_read_register(self.addr, int(spec["reg"]), int(spec["count"]))  # type: ignore[arg-type]

    def make_read(self, reg: int, count: int = 1) -> bytes:
        return build_read_register(self.addr, reg, count)

    def make_write(self, reg: int, value: int) -> bytes:
        return build_write_register(self.addr, reg, value)

    def note_tx(self, payload: bytes, t_us: int, manual: bool = False) -> None:
        """记录「我刚发出去什么」，用于响应配对、超时统计和延迟计算。

        manual=True 表示这是用户在页面上手点的一次寄存器读写，不是周期轮询。
        只有手工读的结果才会写进 last_registers —— 否则轮询每 50ms 就把它
        覆盖掉，页面上「读寄存器」永远只看到轮询的那几个地址。
        """
        self.stats.bytes_out += len(payload)
        req = decode_modbus_request(payload)
        if req is not None:
            self._pending = req
            self._pending_t_us = t_us
            self._pending_manual = manual
            if req.func == MODBUS_FUNC_WRITE:
                # 写指令本身会改变模组状态，跟着更新本地镜像
                if req.reg == REG_ADDRESS and 1 <= req.value <= 0xFE:
                    self.addr = req.value
                elif req.reg == REG_RANGE and req.value > 0:
                    self.range_mm = req.value

    def tick(self, t_us: int, timeout_us: int = 500_000) -> bool:
        """轮询线程定时调用：判定「请求发出去了但没回」。返回是否发生了超时。"""
        if self._pending is not None and t_us - self._pending_t_us > timeout_us:
            self._pending = None
            self.stats.modbus_timeouts += 1
            return True
        return False

    # ------------------------------ 上行 ------------------------------
    def feed(self, data: bytes, t_us: int) -> FeedResult:
        res = FeedResult()
        self.stats.bytes_in += len(data)

        if self.protocol in ("uart", "both"):
            for f in self.uart.feed(data, t_us):
                res.frames.append(f)
                self.last_uart = f
                res.samples.append(self._sample_from_uart(f))

        if self.protocol in ("modbus", "both"):
            for r in self.modbus.feed(data, t_us):
                res.responses.append(r)
                self.last_response = r
                # 先取出「发出去的那个请求」，再清空 pending —— 响应与请求必须配对，
                # 否则手工读一个别的寄存器也会被当成测距样本画到曲线上。
                req, self._pending = self._pending, None
                self._on_response(r, req)
                s = self._sample_from_modbus(r, req)
                if s is not None:
                    res.samples.append(s)
        return res

    def _on_response(self, r: ModbusResponse,
                     req: Optional[ModbusRequest]) -> None:
        if r.is_exception:
            return
        lat = r.t_us - self._pending_t_us
        if 0 <= lat < 10_000_000:
            self.stats.modbus_latency_us = lat
        if req is not None:
            self._last_response_reg = req.reg
        if r.func == MODBUS_FUNC_READ and self._pending_manual:
            reg = req.reg if req is not None else 0
            self.last_registers = (reg, len(r.registers), r.registers)

    def _sample_from_uart(self, f: UartFrame) -> Sample:
        distance = f.distance_mm
        return self._make_sample(
            distance_mm=distance, t_us=f.t_us, source="uart",
            register=None, raw=f.raw,
        )

    def _sample_from_modbus(self, r: ModbusResponse,
                            req: Optional[ModbusRequest]) -> Optional[Sample]:
        """只有「响应正好对上刚发的测距请求」才产出样本。

        手工读寄存器（页面上「读寄存器」按钮）也会回一包，但那个寄存器不是
        轮询方案里的，不能当成测距样本 —— 否则曲线上会突然冒出一个 0x0208
        角度等级的值。
        """
        if req is None or req.func != MODBUS_FUNC_READ:
            return None
        if r.is_exception or not r.registers:
            return None

        regs = r.registers
        if req.reg == REG_ECHO1 and len(regs) >= 6:
            return self._make_sample(
                distance_mm=regs[0], t_us=r.t_us, source="modbus",
                register=REG_ECHO1, raw=r.raw,
                echoes=tuple(regs[0:3]), amps=tuple(regs[3:6]),
            )
        if req.reg == REG_REALTIME and len(regs) >= 1:
            return self._make_sample(
                distance_mm=s16(regs[0]), t_us=r.t_us, source="modbus",
                register=REG_REALTIME, raw=r.raw,
            )
        if req.reg == REG_PROCESSED and len(regs) >= 1:
            return self._make_sample(
                distance_mm=regs[0], t_us=r.t_us, source="modbus",
                register=REG_PROCESSED, raw=r.raw,
            )
        return None

    def _make_sample(self, distance_mm: int, t_us: int, source: str,
                     register: Optional[int], raw: bytes,
                     echoes: Tuple[int, ...] = (),
                     amps: Tuple[int, ...] = ()) -> Sample:
        self.seq += 1
        dt = t_us - self._last_sample_us if self._last_sample_us else 0
        self._last_sample_us = t_us
        self.stats.last_dt_us = dt
        self.stats.samples += 1

        valid = classify_distance(distance_mm, self.range_mm, self.blind_mm)
        if valid in (Validity.OK, Validity.BLIND):
            # 盲区里的读数虽然不精确，但那是「东西已经贴脸了」——必须进滤波器，
            # 否则最该报警的情况反而不报警。无回波/超量程/负值才丢弃。
            tracker = self.tracker.update(distance_mm, t_us)
        else:
            self.stats.invalid_samples += 1
            # 无效帧不进滤波器，免得 0mm 把中值和滑窗带歪
            tracker = TrackerState(
                filtered_mm=self.tracker.last_filtered_mm,
                alarm=self.tracker._alarm,
            )

        s = Sample(
            t_us=t_us, seq=self.seq, distance_mm=distance_mm, source=source,
            register=register, valid=valid, echoes_mm=echoes, amps_mv=amps,
            raw=raw, dt_us=dt, tracker=tracker,
        )
        self.last_sample = s
        return s

    # ------------------------------ 状态 ------------------------------
    def reset_stats(self) -> None:
        self.stats.clear()

    def snapshot(self) -> Dict[str, object]:
        snap: Dict[str, object] = {
            "config": self.config_dict(),
            "profile": self.profile,
            "pending": None if self._pending is None else {
                "addr": self._pending.addr,
                "func": self._pending.func,
                "reg": self._pending.reg,
                "count": self._pending.count,
            },
            "lastRegisters": {
                "reg": self.last_registers[0],
                "count": self.last_registers[1],
                "values": list(self.last_registers[2]),
            },
        }
        if self.last_uart is not None:
            u = self.last_uart
            snap["lastUart"] = {
                "hex": u.hex, "distanceMm": u.distance_mm,
                "dataH": u.data_h, "dataL": u.data_l,
                "sum": u.checksum, "sumCalc": u.checksum_calc,
            }
        if self.last_response is not None:
            r = self.last_response
            snap["lastResponse"] = {
                "hex": r.hex, "kind": r.kind,
                "reg": self._last_response_reg,
                "registers": list(r.registers),
                "value": r.value,
                "exception": r.exception_code,
            }
        return snap
