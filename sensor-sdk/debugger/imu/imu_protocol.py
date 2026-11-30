# -*- coding: utf-8 -*-
"""九轴 IMU 串口协议 —— 纯协议层（零第三方依赖）

分层原则（这是整个 web_debugger 的核心约束）
------------------------------------------------
本文件 **不认识串口、不认识 HTTP、不认识 HTML、不认识 JSON**。
它只做三件事：

    1. 把字节流解析成「帧」          -> FrameDecoder
    2. 把帧里的数值算成物理量          -> ImuAngularEstimator / 各 *_frame 结构
    3. 把上层要下发的指令拼成字节流      -> build_* / ImuDevice.* 命令方法

因此它可以被原样搬到 ESP32-S3 上，也可以被单元测试直接喂字节流验证。
`imu_link.py`（串口）和 `server.py`（网页）都只是它的调用方。

与 Arduino 库 `yabo_ImuSerial/ImuSerial.h|.cpp` 的对应关系（迁移用）
--------------------------------------------------------------
    Python                          C++ (ESP32-S3 上运行)
    ------------------------------  -------------------------------------
    FrameDecoder.feed_byte()        ImuSerial::feed()
    ImuDevice._dispatch()           ImuSerial::dispatch()
    ImuAngularEstimator.update()    ImuSerial::computeAngular()
    ImuAngularEstimator.start_      ImuSerial::calibrateGyro()
        calibration()
    ImuDevice.feed()                ImuSerial::update()
    build_command()                 ImuSerial::sendCommand()
    ImuDevice.set_output_rate()     ImuSerial::setOutputRate()
    ...

两边用同一份测试向量（仓库根 tools/tools_for_yabo_ImuSerial/test_vectors.txt）
验证，结果必须逐帧一致 —— 见 tests/test_protocol.py。

协议要点（《九轴IMU通信协议》串口表）
--------------------------------------------------------------
    帧格式: 0x7E 0x23 | LEN | FUNC | DATA... | CHK
    LEN   : 整帧字节数（= 数据长度 + 5）
    CHK   : 从 0x7E 累加到 CHK 前一字节，取低 8 位
    字节序: 小端；float 为 IEEE754 4 字节小端

    上行(模块->主机) 0x01 版本 / 0x81 校准状态 / 0x04 原始数据 /
                    0x16 四元数 / 0x26 欧拉角 / 0x32 气压
    下行(主机->模块) 0x80 请求版本 / 0x60 设输出频率 / 0x61 设算法类型 /
                    0x70 校准IMU / 0x71 校准磁力计 / 0x73 校准温度 /
                    0xA0 重置用户数据
"""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

__all__ = [
    # 常量
    "HEAD1", "HEAD2", "MIN_FRAME", "MAX_FRAME",
    "ACCEL_SCALE", "GYRO_SCALE", "MAG_SCALE", "RAD2DEG",
    "FUNC_VERSION", "FUNC_CALIB_STATUS", "FUNC_RAW", "FUNC_QUAT",
    "FUNC_EULER", "FUNC_BARO", "FUNC_NAME",
    # 数据结构
    "Vec3", "Quat", "Baro", "ImuStats", "ImuVersion", "CalibStatus",
    "DecodedFrame", "ImuSample", "FeedResult",
    # 解析
    "FrameDecoder", "ImuAngularEstimator", "ImuDevice",
    # 组帧
    "checksum", "build_command", "cmd_query_version", "cmd_set_output_rate",
    "cmd_set_algo_type", "cmd_calibrate_imu", "cmd_calibrate_mag",
    "cmd_calibrate_temp", "cmd_reset_user_data",
]

# ============================== 协议常量 ==============================

HEAD1 = 0x7E
HEAD2 = 0x23
MIN_FRAME = 5          # 7E 23 LEN FUNC CHK
MAX_FRAME = 32         # 缓冲区上限，也是合法 LEN 上限

FUNC_VERSION = 0x01        # 上行：固件版本（主/副/补丁）
FUNC_CALIB_STATUS = 0x81   # 上行：校准状态（功能字 + 状态）
FUNC_RAW = 0x04            # 上行：原始数据 acc*3 + gyro*3 + mag*3 (LEN=23)
FUNC_QUAT = 0x16           # 上行：四元数 4*float            (LEN=21)
FUNC_EULER = 0x26          # 上行：欧拉角 3*float(弧度)       (LEN=17)
FUNC_BARO = 0x32           # 上行：气压 4*float（仅十轴）      (LEN=21)

FUNC_NAME = {
    FUNC_VERSION: "版本",
    FUNC_CALIB_STATUS: "校准状态",
    FUNC_RAW: "原始数据",
    FUNC_QUAT: "四元数",
    FUNC_EULER: "欧拉角",
    FUNC_BARO: "气压",
    0x60: "设输出频率",
    0x61: "设算法类型",
    0x70: "校准IMU",
    0x71: "校准磁力计",
    0x73: "校准温度",
    0x80: "请求版本",
    0xA0: "重置用户数据",
}

# 量程换算（协议表 Y52）
ACCEL_SCALE = 16.0 / 32767.0                              # -> g
GYRO_SCALE = (2000.0 / 32767.0) * (math.pi / 180.0)       # -> rad/s
MAG_SCALE = 800.0 / 32767.0                               # -> 单位随模块
RAD2DEG = 180.0 / math.pi

# 协议允许最高 100Hz 输出，故两个真实 0x04 帧间隔不可能小于 10ms。
# 取 5ms 作绝对下限：更小的只可能是「多帧攒在缓冲区里」的产物。
MIN_ALPHA_DT_US = 5000

# 0x61 指令的算法类型取值
ALGO_6AXIS = 6
ALGO_9AXIS = 9


def _safe(v: float) -> float:
    """JSON 不支持 NaN/Inf，出口统一清洗，避免把脏数据塞给前端。"""
    return v if math.isfinite(v) else 0.0


# ============================== 数据结构 ==============================


@dataclass
class Vec3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def __sub__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x - o.x, self.y - o.y, self.z - o.z)

    def __add__(self, o: "Vec3") -> "Vec3":
        return Vec3(self.x + o.x, self.y + o.y, self.z + o.z)

    def __truediv__(self, k: float) -> "Vec3":
        return Vec3(self.x / k, self.y / k, self.z / k)

    def scaled(self, k: float) -> "Vec3":
        return Vec3(self.x * k, self.y * k, self.z * k)

    def to_list(self) -> List[float]:
        return [_safe(self.x), _safe(self.y), _safe(self.z)]

    def norm(self) -> float:
        return math.sqrt(self.x * self.x + self.y * self.y + self.z * self.z)


@dataclass
class Quat:
    """Q0 = w，Q1..Q3 = x,y,z"""
    w: float = 1.0
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    def to_list(self) -> List[float]:
        return [_safe(self.w), _safe(self.x), _safe(self.y), _safe(self.z)]


@dataclass
class Baro:
    height: float = 0.0            # m，相对开机点
    temperature: float = 0.0       # 摄氏度
    pressure: float = 0.0          # Pa
    pressure_contrast: float = 0.0  # 开机参考气压 Pa

    def to_dict(self) -> dict:
        return {
            "height": _safe(self.height),
            "temperature": _safe(self.temperature),
            "pressure": _safe(self.pressure),
            "pressureContrast": _safe(self.pressure_contrast),
        }


@dataclass
class ImuVersion:
    major: int = 0
    minor: int = 0
    patch: int = 0

    def __str__(self) -> str:
        return f"{self.major}.{self.minor}.{self.patch}"


@dataclass
class CalibStatus:
    func: int = 0        # 0x70 / 0x71 / 0x73
    success: bool = False


@dataclass
class ImuStats:
    """排查「为什么读不到数据」的第一现场。"""
    frames: int = 0           # 校验正确的总帧数
    raw_frames: int = 0       # 0x04
    euler_frames: int = 0     # 0x26
    quat_frames: int = 0      # 0x16
    baro_frames: int = 0      # 0x32
    version_frames: int = 0   # 0x01
    calib_frames: int = 0     # 0x81
    other_frames: int = 0     # 其它功能字
    checksum_errors: int = 0
    length_errors: int = 0
    decode_errors: int = 0    # 长度合法但数据不够
    bytes_in: int = 0

    def to_dict(self) -> dict:
        return {
            "frames": self.frames,
            "raw": self.raw_frames,
            "euler": self.euler_frames,
            "quat": self.quat_frames,
            "baro": self.baro_frames,
            "version": self.version_frames,
            "calib": self.calib_frames,
            "other": self.other_frames,
            "chkErr": self.checksum_errors,
            "lenErr": self.length_errors,
            "decErr": self.decode_errors,
            "bytesIn": self.bytes_in,
        }


@dataclass
class DecodedFrame:
    """一个校验通过、长度正确的完整帧（协议层产物，不含物理量换算）。"""
    func: int
    length: int          # LEN 字段（整帧字节数）
    payload: bytes       # FUNC 之后、CHK 之前的数据区
    raw: bytes           # 整帧原始字节，用于十六进制监视
    t_us: int            # 解析到该帧的时刻（微秒，单调时钟）

    @property
    def name(self) -> str:
        return FUNC_NAME.get(self.func, f"0x{self.func:02X}")


@dataclass
class ImuSample:
    """一帧 0x04 衍生的完整快照 —— 这是前端画曲线的最小单位。"""
    t_us: int
    seq: int
    accel_g: Vec3
    omega: Vec3        # 已扣零偏、已过死区   rad/s
    alpha: Vec3        # 角加速度            rad/s^2
    alpha_valid: bool
    gyro_raw: Vec3     # 原始角速度（未扣零偏） rad/s
    gyro_lsb: Tuple[int, int, int]
    accel_lsb: Tuple[int, int, int]
    mag_lsb: Tuple[int, int, int]
    mag: Vec3
    euler: Vec3        # rad（最近一次 0x26）
    quat: Quat         # 最近一次 0x16
    dt: float          # 与上一帧的间隔，秒；0 表示不可用

    def to_wire(self) -> dict:
        """前端 / 未来 ESP32 发送端共用的 JSON 结构。

        键名刻意用短名：100Hz 时每帧都要发，省一半带宽。
        未来的 ESP32-S3 只要吐同样结构的 JSON，网页端一行都不用改。
        """
        return {
            "t": self.t_us,
            "s": self.seq,
            "a": self.accel_g.to_list(),                      # 加速度 g
            "o": self.omega.to_list(),                        # 角速度 rad/s（处理过）
            "al": self.alpha.to_list(),                       # 角加速度 rad/s^2
            "av": 1 if self.alpha_valid else 0,
            "g": self.gyro_raw.to_list(),                     # 角速度 rad/s（原始）
            "e": self.euler.to_list(),
            "q": self.quat.to_list(),
            "m": self.mag.to_list(),
            "dt": _safe(self.dt),
            "lsb": {
                "a": list(self.accel_lsb),
                "g": list(self.gyro_lsb),
                "m": list(self.mag_lsb),
            },
        }


@dataclass
class FeedResult:
    """一次 feed() 的产物：新样本 + 本次解出的全部帧（供原始帧监视器）。"""
    samples: List[ImuSample] = field(default_factory=list)
    frames: List[DecodedFrame] = field(default_factory=list)


# ============================== 组帧 ==============================


def checksum(buf: Sequence[int]) -> int:
    """从包头1累加到校验位前一字节，取低 8 位。"""
    return sum(buf) & 0xFF


def build_command(func: int, params: bytes = b"") -> bytes:
    """按协议组一条下行帧：7E 23 LEN FUNC params... CHK

    LEN = 整帧字节数 = 4 + len(params) + 1。
    """
    n = 4 + len(params) + 1
    if n > MAX_FRAME:
        raise ValueError(f"帧过长: {n} > {MAX_FRAME}")
    body = bytes([HEAD1, HEAD2, n, func]) + bytes(params)
    return body + bytes([checksum(body)])


def cmd_query_version() -> bytes:
    """请求固件版本号（协议给出的样例帧，固定 0x29 校验位）。"""
    return build_command(0x80, bytes([0x01, 0x00]))


def cmd_set_output_rate(hz: int) -> bytes:
    """设置数据输出频率，10~100Hz，无返回。"""
    hz = max(10, min(100, int(hz)))
    return build_command(0x60, bytes([hz, 0x5F]))


def cmd_set_algo_type(algo: int) -> bytes:
    """设置算法类型：6=六轴，9=九轴（仅九轴/十轴模块可切）。无返回。"""
    return build_command(0x61, bytes([algo, 0x5F]))


def _calib_cmd(func: int, start: bool) -> bytes:
    return build_command(func, bytes([0x01 if start else 0x00, 0x5F]))


def cmd_calibrate_imu(start: bool = True) -> bytes:
    """校准陀螺仪与加速度计。参数1=1 开始，0 清除校准值。会回 0x81。"""
    return _calib_cmd(0x70, start)


def cmd_calibrate_mag(start: bool = True) -> bytes:
    """校准磁力计。会回 0x81。"""
    return _calib_cmd(0x71, start)


def cmd_calibrate_temp(temperature_c: float) -> bytes:
    """校准温度：T_100 = (参数2<<8)|参数1，参数3 固定 0x5F。

    注意：协议表格里这一行的 LEN 写成 0x07，但该帧实际是
    7E 23 LEN 73 P1 P2 5F CHK = 8 字节，按「长度=整帧字节数」应为 0x08。
    这里按 8 字节正确组帧，并在 README 里列为待厂家确认项。
    """
    t100 = int(round(temperature_c * 100.0)) & 0xFFFF
    return build_command(0x73, bytes([t100 & 0xFF, (t100 >> 8) & 0xFF, 0x5F]))


def cmd_reset_user_data() -> bytes:
    """重置用户数据（协议样例帧校验位固定 0xA8）。"""
    return build_command(0xA0, bytes([0x01, 0x5F]))


# ============================== 帧解析状态机 ==============================


class FrameDecoder:
    """逐字节状态机：从任意字节流中找出合法帧。

    纯逻辑，不含任何物理量换算，也不含任何 IO。
    非法长度 / 校验失败只计数并丢弃，不会抛异常 —— 串口噪声是常态。
    """

    S_HEAD1, S_HEAD2, S_LEN, S_BODY = 0, 1, 2, 3

    def __init__(self, stats: Optional[ImuStats] = None) -> None:
        self.stats = stats if stats is not None else ImuStats()
        self._buf = bytearray(MAX_FRAME)
        self._len = 0     # 本帧 LEN 字段
        self._idx = 0     # 已收字节数
        self._state = self.S_HEAD1

    def reset(self) -> None:
        """断线重连后调用，丢弃半帧残留。"""
        self._idx = 0
        self._len = 0
        self._state = self.S_HEAD1

    # ---------------------------------------------------------------
    def feed_byte(self, byte: int, t_us: int) -> Optional[DecodedFrame]:
        """喂一个字节。返回一个校验通过的完整帧，否则 None。"""
        st = self._state

        if st == self.S_HEAD1:
            if byte == HEAD1:
                self._buf[0] = byte
                self._idx = 1
                self._state = self.S_HEAD2
            return None

        if st == self.S_HEAD2:
            if byte == HEAD2:
                self._buf[1] = byte
                self._idx = 2
                self._state = self.S_LEN
            elif byte == HEAD1:
                # 连续 0x7E：帧头被重复，留在原地
                self._buf[0] = byte
                self._idx = 1
            else:
                self._state = self.S_HEAD1
            return None

        if st == self.S_LEN:
            if byte < MIN_FRAME or byte > MAX_FRAME:
                # 长度不合理 -> 刚才那两个字节是假帧头，重新找
                self.stats.length_errors += 1
                self._state = self.S_HEAD1
                return None
            self._len = byte
            self._buf[2] = byte
            self._idx = 3
            self._state = self.S_BODY
            return None

        # S_BODY：收数据 + 校验位
        self._buf[self._idx] = byte
        self._idx += 1
        if self._idx < self._len:
            return None

        self._state = self.S_HEAD1
        n = self._len
        ok = checksum(memoryview(self._buf)[: n - 1]) == self._buf[n - 1]
        if not ok:
            self.stats.checksum_errors += 1
            return None

        self.stats.frames += 1
        raw = bytes(self._buf[:n])
        return DecodedFrame(
            func=raw[3],
            length=n,
            payload=raw[4:-1],
            raw=raw,
            t_us=t_us,
        )

    def feed(self, data: bytes, t_us: int) -> List[DecodedFrame]:
        """喂一段字节。同一段内所有帧共享同一个 t_us。"""
        if not data:
            return []
        self.stats.bytes_in += len(data)
        out: List[DecodedFrame] = []
        for b in data:
            f = self.feed_byte(b, t_us)
            if f is not None:
                out.append(f)
        return out


# ============================== 角速度 / 角加速度 ==============================


class ImuAngularEstimator:
    """零偏 + 死区 + 差分求角加速度 + 一阶低通。

    与 C++ 的 ImuSerial::computeAngular() 逐行对应，改这里必须同步改那边。
    """

    def __init__(
        self,
        alpha_lowpass_hz: float = 0.0,
        gyro_deadband: float = 0.0,
        max_alpha_dt: float = 0.25,
    ) -> None:
        self.bias = Vec3()
        self.gyro_deadband = max(0.0, gyro_deadband)
        self.alpha_lowpass_hz = max(0.0, alpha_lowpass_hz)
        self.max_alpha_dt = max_alpha_dt if max_alpha_dt > 0 else 0.25

        self._prev_omega = Vec3()
        self._prev_us = 0
        self._have_prev = False
        self._alpha_lpf = Vec3()
        self._seq = 0
        self.last_dt = 0.0

        # 零偏校准累加状态
        self._calib_target = 0
        self._calib_count = 0
        self._calib_sum = Vec3()

    # ---------------------------- 调参 ----------------------------
    def set_bias(self, bias: Vec3) -> None:
        self.bias = Vec3(bias.x, bias.y, bias.z)
        self._have_prev = False

    def clear_bias(self) -> None:
        self.bias = Vec3()
        self._have_prev = False

    def set_alpha_lowpass(self, hz: float) -> None:
        self.alpha_lowpass_hz = max(0.0, hz)

    def set_gyro_deadband(self, rad_per_sec: float) -> None:
        self.gyro_deadband = max(0.0, rad_per_sec)

    def set_max_alpha_dt(self, seconds: float) -> None:
        self.max_alpha_dt = seconds if seconds > 0 else 0.25

    def reset(self) -> None:
        self._prev_omega = Vec3()
        self._prev_us = 0
        self._have_prev = False
        self._alpha_lpf = Vec3()
        self._seq = 0
        self.last_dt = 0.0

    # ------------------------- 零偏校准 -------------------------
    def start_calibration(self, samples: int) -> None:
        """开始采集零偏：模块必须保持静止。"""
        self._calib_sum = Vec3()
        self._calib_count = 0
        self._calib_target = max(1, int(samples))
        self._have_prev = False
        self._alpha_lpf = Vec3()

    @property
    def calibrating(self) -> bool:
        return self._calib_target > 0

    @property
    def calibration_progress(self) -> Tuple[int, int]:
        return self._calib_count, self._calib_target

    def cancel_calibration(self) -> None:
        self._calib_target = 0
        self._calib_count = 0
        self._calib_sum = Vec3()
        self._have_prev = False

    # ---------------------------- 核心 ----------------------------
    def update(
        self, gyro_raw: Vec3, t_us: int
    ) -> Optional[Tuple[Vec3, Vec3, bool, int, float]]:
        """输入一帧原始角速度。

        返回 (omega, alpha, alpha_valid, seq, dt)；
        校准期间返回 None（不发布数据，与 C++ 行为一致）。
        """
        # ---- 0. 校准模式：只累加原始值 ----
        if self._calib_target > 0:
            self._calib_sum = self._calib_sum + gyro_raw
            self._calib_count += 1
            if self._calib_count >= self._calib_target:
                n = float(self._calib_count)
                self.bias = self._calib_sum / n
                self._calib_target = 0
                self._calib_count = 0
                self._calib_sum = Vec3()
                self._have_prev = False
                self._alpha_lpf = Vec3()
            return None

        # ---- 1. 扣零偏 ----
        w = gyro_raw - self.bias

        # ---- 2. 静止死区：把残余零偏钳到 0，否则静止时 alpha 会一直抖 ----
        db = self.gyro_deadband
        if db > 0.0:
            if -db < w.x < db:
                w.x = 0.0
            if -db < w.y < db:
                w.y = 0.0
            if -db < w.z < db:
                w.z = 0.0

        self._seq += 1
        alpha = Vec3()
        alpha_valid = False
        dt = 0.0

        # ---- 3. 差分求角加速度 ----
        if self._have_prev:
            # uint32 回绕（ESP32 上 micros() 约 71 分钟回绕一次）
            dt_us = (t_us - self._prev_us) & 0xFFFFFFFF
            dt = dt_us * 1e-6

            if dt_us >= MIN_ALPHA_DT_US and dt <= self.max_alpha_dt:
                a = (w - self._prev_omega) / dt

                if self.alpha_lowpass_hz > 0.0:
                    # 一阶低通，k 随实际采样间隔自适应
                    tau = 1.0 / (2.0 * math.pi * self.alpha_lowpass_hz)
                    k = min(1.0, dt / (tau + dt))
                    self._alpha_lpf = Vec3(
                        self._alpha_lpf.x + k * (a.x - self._alpha_lpf.x),
                        self._alpha_lpf.y + k * (a.y - self._alpha_lpf.y),
                        self._alpha_lpf.z + k * (a.z - self._alpha_lpf.z),
                    )
                    a = self._alpha_lpf
                else:
                    self._alpha_lpf = a

                alpha = a
                alpha_valid = True
                self.last_dt = dt
            else:
                # 间隔过大（断流）/ 过小（攒批）/ 为 0：dt 不可信，重置滤波
                self._alpha_lpf = Vec3()
                self.last_dt = 0.0
        else:
            self._alpha_lpf = Vec3()
            self.last_dt = 0.0

        self._prev_omega = Vec3(w.x, w.y, w.z)
        self._prev_us = t_us
        self._have_prev = True

        return w, alpha, alpha_valid, self._seq, dt


# ============================== 设备门面 ==============================


class ImuDevice:
    """解析 + 状态缓存 + 配置。上层（串口 / HTTP / 网页）只跟它打交道。

    对应 C++ 的 ImuSerial 类，接口刻意保持相似，方便迁移。
    """

    def __init__(
        self,
        alpha_lowpass_hz: float = 0.0,
        gyro_deadband: float = 0.0,
        max_alpha_dt: float = 0.25,
    ) -> None:
        self.stats = ImuStats()
        self.decoder = FrameDecoder(self.stats)
        self.estimator = ImuAngularEstimator(
            alpha_lowpass_hz=alpha_lowpass_hz,
            gyro_deadband=gyro_deadband,
            max_alpha_dt=max_alpha_dt,
        )

        # 最近一次各类型帧的结果
        self.accel_g = Vec3()
        self.mag = Vec3()
        self.euler = Vec3()
        self.quat = Quat()
        self.baro = Baro()
        self.accel_lsb: Tuple[int, int, int] = (0, 0, 0)
        self.gyro_lsb: Tuple[int, int, int] = (0, 0, 0)
        self.mag_lsb: Tuple[int, int, int] = (0, 0, 0)
        self.gyro_raw = Vec3()

        self.version: Optional[ImuVersion] = None
        self.calib_status: Optional[CalibStatus] = None

        # 一次 feed() 内解出的 0x04 帧数：>1 说明帧是攒批到达的
        self._raw_in_batch = 0

    # --------------------------- 配置 ---------------------------
    def configure(
        self,
        alpha_lowpass_hz: Optional[float] = None,
        gyro_deadband: Optional[float] = None,
        max_alpha_dt: Optional[float] = None,
    ) -> None:
        if alpha_lowpass_hz is not None:
            self.estimator.set_alpha_lowpass(alpha_lowpass_hz)
        if gyro_deadband is not None:
            self.estimator.set_gyro_deadband(gyro_deadband)
        if max_alpha_dt is not None:
            self.estimator.set_max_alpha_dt(max_alpha_dt)

    def config_dict(self) -> dict:
        e = self.estimator
        return {
            "alphaLowpassHz": e.alpha_lowpass_hz,
            "gyroDeadband": e.gyro_deadband,
            "maxAlphaDt": e.max_alpha_dt,
            "bias": [e.bias.x, e.bias.y, e.bias.z],
            "calibrating": e.calibrating,
            "calibProgress": list(e.calibration_progress),
        }

    # --------------------------- 读取 ---------------------------
    def feed(self, data: bytes, t_us: int) -> FeedResult:
        """喂入串口字节，返回本次解出的样本与帧。"""
        frames = self.decoder.feed(data, t_us)
        res = FeedResult(frames=frames)
        self._raw_in_batch = 0
        for f in frames:
            s = self._dispatch(f)
            if s is not None:
                res.samples.append(s)

        # 一次 feed 就解出多帧 => 帧该逐帧到达却攒成了一批。
        # 此时最后一帧与前一帧的解析时间差只有几十微秒，差分会把噪声放大几十倍。
        # 宁可将这一批的 alpha 全部作废，也不给控制环一个假尖峰。
        if self._raw_in_batch > 1 and res.samples:
            for s in res.samples:
                s.alpha = Vec3()
                s.alpha_valid = False
                s.dt = 0.0
            self.estimator.last_dt = 0.0
        return res

    def snapshot(self) -> dict:
        """当前完整状态（网页首屏 / 断线重连时用）。"""
        return {
            "accelG": self.accel_g.to_list(),
            "mag": self.mag.to_list(),
            "euler": self.euler.to_list(),
            "quat": self.quat.to_list(),
            "gyro": self.gyro_raw.to_list(),
            "omega": [self.estimator._prev_omega.x if self.estimator._have_prev else 0.0,
                      self.estimator._prev_omega.y if self.estimator._have_prev else 0.0,
                      self.estimator._prev_omega.z if self.estimator._have_prev else 0.0],
            "baro": self.baro.to_dict(),
            "accelLsb": list(self.accel_lsb),
            "gyroLsb": list(self.gyro_lsb),
            "magLsb": list(self.mag_lsb),
            "version": None if self.version is None else {
                "major": self.version.major,
                "minor": self.version.minor,
                "patch": self.version.patch,
                "text": str(self.version),
            },
            "calibStatus": None if self.calib_status is None else {
                "func": self.calib_status.func,
                "success": self.calib_status.success,
                "name": FUNC_NAME.get(self.calib_status.func, f"0x{self.calib_status.func:02X}"),
            },
            "stats": self.stats.to_dict(),
            "config": self.config_dict(),
        }

    # --------------------------- 校准 ---------------------------
    def start_bias_calibration(self, samples: int = 100) -> None:
        self.estimator.start_calibration(samples)

    # --------------------------- 分发 ---------------------------
    def _dispatch(self, f: DecodedFrame) -> Optional[ImuSample]:
        func = f.func
        p = f.payload

        if func == FUNC_RAW:
            # acc*3 + gyro*3 + mag*3，小端 int16
            if len(p) < 18:
                self.stats.decode_errors += 1
                return None
            ax, ay, az, gx, gy, gz, mx, my, mz = struct.unpack_from("<9h", p, 0)

            self.accel_lsb = (ax, ay, az)
            self.gyro_lsb = (gx, gy, gz)
            self.mag_lsb = (mx, my, mz)

            self.accel_g = Vec3(ax * ACCEL_SCALE, ay * ACCEL_SCALE, az * ACCEL_SCALE)
            self.mag = Vec3(mx * MAG_SCALE, my * MAG_SCALE, mz * MAG_SCALE)
            self.gyro_raw = Vec3(gx * GYRO_SCALE, gy * GYRO_SCALE, gz * GYRO_SCALE)

            out = self.estimator.update(self.gyro_raw, f.t_us)
            self._raw_in_batch += 1
            self.stats.raw_frames += 1

            if out is None:
                # 正在校准零偏：不发布（与 C++ 一致）
                return None

            omega, alpha, valid, seq, dt = out
            return ImuSample(
                t_us=f.t_us,
                seq=seq,
                accel_g=self.accel_g,
                omega=omega,
                alpha=alpha,
                alpha_valid=valid,
                gyro_raw=self.gyro_raw,
                gyro_lsb=(gx, gy, gz),
                accel_lsb=(ax, ay, az),
                mag_lsb=(mx, my, mz),
                mag=self.mag,
                euler=Vec3(self.euler.x, self.euler.y, self.euler.z),
                quat=Quat(self.quat.w, self.quat.x, self.quat.y, self.quat.z),
                dt=dt,
            )

        if func == FUNC_EULER:
            if len(p) < 12:
                self.stats.decode_errors += 1
                return None
            self.euler = Vec3(*struct.unpack_from("<3f", p, 0))
            self.stats.euler_frames += 1
            return None

        if func == FUNC_QUAT:
            if len(p) < 16:
                self.stats.decode_errors += 1
                return None
            self.quat = Quat(*struct.unpack_from("<4f", p, 0))
            self.stats.quat_frames += 1
            return None

        if func == FUNC_BARO:
            if len(p) < 16:
                self.stats.decode_errors += 1
                return None
            h, t, pr, pc = struct.unpack_from("<4f", p, 0)
            self.baro = Baro(h, t, pr, pc)
            self.stats.baro_frames += 1
            return None

        if func == FUNC_VERSION:
            if len(p) < 3:
                self.stats.decode_errors += 1
                return None
            self.version = ImuVersion(p[0], p[1], p[2])
            self.stats.version_frames += 1
            return None

        if func == FUNC_CALIB_STATUS:
            if len(p) < 2:
                self.stats.decode_errors += 1
                return None
            self.calib_status = CalibStatus(p[0], p[1] != 0)
            self.stats.calib_frames += 1
            return None

        self.stats.other_frames += 1
        return None


# ============================== 自检 ==============================

if __name__ == "__main__":
    # 协议文档里的样例帧：请求固件版本号
    sample = bytes([0x7E, 0x23, 0x07, 0x80, 0x01, 0x00, 0x29])
    assert checksum(sample[:-1]) == sample[-1], "协议样例帧校验不通过"
    assert cmd_query_version() == sample, cmd_query_version().hex(" ")

    # 组一帧原始数据验证往返
    payload = struct.pack("<9h", 0, 0, 32767, 0, 0, 32767, 0, 0, 0)
    frame = build_command(FUNC_RAW, payload)
    dev = ImuDevice()
    res = dev.feed(frame, 1_000_000)
    assert len(res.samples) == 1, res
    s = res.samples[0]
    assert abs(s.accel_g.z - 16.0) < 1e-4, s.accel_g.z
    print("imu_protocol.py 自检通过：", frame.hex(" ").upper())
