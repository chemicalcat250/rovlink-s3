# -*- coding: utf-8 -*-
"""DYP-L08 超声波模组调试网页的服务端：HTTP 静态页 + SSE 实时推流 + 下发触发/轮询。

职责边界（只做搬运和调度，不做解析）：
    dyp_protocol.py  协议解析 / 校验 / 寄存器编解码 / 滤波   <- 可迁移 ESP32-S3
    dyp_link.py      串口读写 / 触发脉冲 / 模拟器
    server.py        Web 服务 + 轮询调度（本文件）
    static/*         网页（纯展示）

启动：
    uv run python -m ultrasonic.server --port COM7 --mode auto
    uv run python -m ultrasonic.server --simulate
"""

from __future__ import annotations

import argparse
import json
import mimetypes
import os
import threading
import time
import traceback
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, unquote, urlparse

from .dyp_link import DypLink, list_ports, open_link
from .dyp_protocol import (
    MIN_TRIGGER_PERIOD_US, POLL_PROFILES, REG_BAUD, REG_NAMES, REG_SLEEP,
    BAUD_CODES, DypDevice, profile_min_period_us,
)

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"

SAMPLE_RING = 30000      # 保留最近约 10 分钟 @50Hz
FRAME_RING = 400         # 原始帧监视器保留的条数
PUSH_INTERVAL = 0.033    # SSE 推送节拍，约 30fps

MODES = ("auto", "uart", "modbus", "listen")
TRIGGER_METHODS = ("byte", "rts", "dtr", "none")


def protocol_for_mode(mode: str) -> str:
    """模式 -> 该喂哪个解码器。auto/listen 两种都喂，才能被动识别。"""
    return {"uart": "uart", "modbus": "modbus"}.get(mode, "both")


# ==========================================================================
# 数据中枢：串口线程 <-> HTTP 线程之间唯一的共享状态
# ==========================================================================
class Hub:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self._lock = threading.RLock()

        self.device = DypDevice(
            addr=args.addr,
            range_mm=args.range_mm,
            blind_mm=args.blind_mm,
            profile=args.profile,
            ema_alpha=args.ema_alpha,
            threshold_mm=args.threshold_mm,
        )

        self.link: Optional[DypLink] = None
        self._reader: Optional[threading.Thread] = None
        self._poller: Optional[threading.Thread] = None
        self._running = False

        self.mode = args.mode if args.mode in MODES else "auto"
        self.interval_ms = int(args.interval_ms)
        self.trigger_method = args.trigger if args.trigger in TRIGGER_METHODS else "byte"
        self.simulate = bool(args.simulate)

        self.samples: Deque[Any] = deque(maxlen=SAMPLE_RING)
        self.total = 0
        self.frames: Deque[Tuple[int, Dict[str, Any]]] = deque(maxlen=FRAME_RING)
        self.frame_total = 0

        self._stamps: Deque[float] = deque()
        self.rate = 0.0
        self.last_error: Optional[str] = None
        self.started_at = time.time()

        # 协议探测结果（自动模式/手动探测都写这里）
        self.probe: Dict[str, Any] = {
            "status": "idle", "protocol": None, "detail": "", "at": 0.0,
        }
        self._probe_wanted = False

        self._next_action_us = 0
        self._dirty = False
        # Modbus 是「一问一答」：轮询和页面上手点的读写不能同时发，否则
        # 响应会和请求错配（A 的回包被当成 B 的答案）。所有下发都走这把锁。
        self._tx_gate = threading.Lock()

    # ------------------------------ 连接 ------------------------------
    def connect(self, port: Optional[str], baud: int, simulate: bool,
                mode: Optional[str] = None,
                interval_ms: Optional[int] = None,
                trigger: Optional[str] = None) -> Dict[str, Any]:
        self.disconnect()
        try:
            link = open_link(port=port, baud=baud, simulate=simulate)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"{type(exc).__name__}: {exc}"
            return {"ok": False, "error": self.last_error}

        if mode in MODES:
            self.mode = mode
        if trigger in TRIGGER_METHODS:
            self.trigger_method = trigger
        if interval_ms:
            self.interval_ms = int(interval_ms)

        with self._lock:
            old = self.device
            self.link = link
            self.simulate = simulate
            self.device = DypDevice(
                addr=old.addr,
                range_mm=old.range_mm,
                blind_mm=old.blind_mm,
                profile=old.profile,
                median=old.tracker.median_size,
                ema_alpha=old.tracker.ema_alpha,
                threshold_mm=old.tracker.threshold_mm,
            )
            self.device.set_protocol(protocol_for_mode(self.mode))
            self.samples.clear()
            self.frames.clear()
            self._stamps.clear()
            # 注意：total / frame_total 不清零。它们同时是 SSE 客户端的游标，
            # 清零会让已经连着的页面永远追不上（cursor >= total 判成没事可做），
            # 曲线从此不动。只清缓冲，游标继续往前走。
            self.rate = 0.0
            self.last_error = None
            self.probe = {"status": "idle", "protocol": None, "detail": "", "at": 0.0}
            self._probe_wanted = self.mode == "auto"
            self._next_action_us = 0
            self._running = True

        self._reader = threading.Thread(target=self._reader_loop, name="dyp-reader", daemon=True)
        self._poller = threading.Thread(target=self._poller_loop, name="dyp-poller", daemon=True)
        self._reader.start()
        self._poller.start()
        return {"ok": True, "link": link.info(), "mode": self.mode}

    def disconnect(self) -> None:
        with self._lock:
            self._running = False
            link, self.link = self.link, None
        for th in (self._poller, self._reader):
            if th is not None and th.is_alive():
                th.join(timeout=1.0)
        self._poller = self._reader = None
        if link is not None:
            try:
                link.close()
            except Exception:
                pass

    @property
    def connected(self) -> bool:
        link = self.link
        if link is None:
            return False
        try:
            return bool(link.info().get("open", True))
        except Exception:  # noqa: BLE001
            return True

    # ---------------------------- 读线程 ----------------------------
    def _reader_loop(self) -> None:
        while self._running:
            link = self.link
            if link is None:
                break
            try:
                data = link.read()
            except Exception as exc:  # noqa: BLE001
                self.last_error = f"读串口失败: {exc}"
                time.sleep(0.2)
                continue
            if not data:
                if not self.connected:
                    self.last_error = "串口已断开（被拔掉或被别的程序占用）"
                time.sleep(0.002)
                continue

            t_us = time.perf_counter_ns() // 1000
            try:
                res = self.device.feed(data, t_us)
            except Exception:  # noqa: BLE001  解析器绝不能把线程弄死
                self.last_error = "解析异常: " + traceback.format_exc(limit=2)
                continue

            if not res.frames and not res.responses and not res.samples:
                continue

            now = time.monotonic()
            with self._lock:
                for f in res.frames:
                    self._push_row("rx", f.raw, "uart",
                                   f"距离 {f.distance_mm}mm  和={f.checksum:02X}")
                for r in res.responses:
                    note = (f"异常码 {r.exception_code}" if r.is_exception
                            else (f"读 {len(r.registers)} 寄存器"
                                  if r.kind == "read" else f"写 0x{int(r.value or 0):04X}"))
                    self._push_row("rx", r.raw, "modbus", note)
                for s in res.samples:
                    self.samples.append(s)
                    self.total += 1
                    self._stamps.append(now)

                while self._stamps and now - self._stamps[0] > 1.5:
                    self._stamps.popleft()
                if len(self._stamps) >= 2:
                    span = self._stamps[-1] - self._stamps[0]
                    self.rate = (len(self._stamps) - 1) / span if span > 1e-6 else 0.0

    # ---------------------------- 轮询线程 ----------------------------
    def _poller_loop(self) -> None:
        while self._running:
            try:
                if self._probe_wanted:
                    self._probe_wanted = False
                    self._run_probe()

                now_us = time.perf_counter_ns() // 1000
                self.device.tick(now_us)

                if self.mode == "uart" and now_us >= self._next_action_us:
                    self._trigger_uart()
                elif self.mode == "modbus" and now_us >= self._next_action_us:
                    self._poll_modbus()
                elif self.mode in ("auto", "listen"):
                    self._next_action_us = now_us + 20_000
            except Exception:  # noqa: BLE001
                self.last_error = "轮询异常: " + traceback.format_exc(limit=2)
                time.sleep(0.1)
                continue
            time.sleep(0.002)

    def _trigger_uart(self) -> None:
        link = self.link
        if link is None:
            return
        n = link.trigger(self.trigger_method)
        if n:
            self._push_row("tx", b"\x00", "uart", f"触发脉冲（{self.trigger_method}）")
        now_us = time.perf_counter_ns() // 1000
        self._next_action_us = now_us + self.effective_interval_us()

    def _poll_modbus(self) -> None:
        link = self.link
        if link is None:
            return
        payload = self.device.make_poll()
        spec = POLL_PROFILES[self.device.profile]
        self._send_request(payload, note=f"轮询 0x{int(spec['reg']):04X} ×{int(spec['count'])}")
        self._next_action_us = time.perf_counter_ns() // 1000 + self.effective_interval_us()

    def _send_request(self, payload: bytes, note: str,
                      manual: bool = False, wait_s: float = 0.45) -> bool:
        """半双工 Modbus：等到上一个请求有回音（或超时）再发下一个。"""
        link = self.link
        if link is None:
            return False
        with self._tx_gate:
            end = time.monotonic() + wait_s
            while self.device._pending is not None and time.monotonic() < end:
                time.sleep(0.002)
            self.device.note_tx(payload, time.perf_counter_ns() // 1000, manual=manual)
            link.write(payload)
            self._push_row("tx", payload, "modbus", note)
        return True

    def effective_interval_us(self) -> int:
        """把用户设的间隔夹到协议允许的范围内（触发 >33ms / 处理值 >150ms）。"""
        floor = MIN_TRIGGER_PERIOD_US
        if self.mode == "modbus":
            floor = max(floor, profile_min_period_us(self.device.profile))
        return max(floor, int(self.interval_ms) * 1000)

    # ---------------------------- 协议探测 ----------------------------
    def request_probe(self) -> Dict[str, Any]:
        if self.link is None:
            return {"ok": False, "error": "未连接"}
        self._probe_wanted = True
        with self._lock:
            self.probe = {"status": "running", "protocol": None,
                          "detail": "正在探测…", "at": time.time()}
        return {"ok": True}

    def _run_probe(self) -> None:
        """先试 Modbus（信息量最大），再来两次 UART 触发，最后退回被动监听。

        探测期间不跑正常轮询 —— 两种协议的字节混在一起会互相干扰统计。
        """
        link = self.link
        if link is None:
            return
        with self._lock:
            self.probe = {"status": "running", "protocol": None,
                          "detail": "正在探测…", "at": time.time()}

        try:
            link.drain()
        except Exception:
            pass

        # 打开串口时 DTR/RTS 的跳变会让 ESP32 复位一次，透明桥要重新启动。
        # 等它起来再探测，否则前几个请求会打在启动过程中。
        time.sleep(2.0)

        # 探测一步一步来：先只听 Modbus（字节全是 Modbus 的），收不到再换 UART。
        # 同时听两种协议会让对方的字节污染统计。
        found: Optional[str] = None
        detail = ""
        self.device.set_protocol("modbus")

        # ---- 1) Modbus：读实时值 ----
        before = self.device.stats.modbus_responses
        payload = self.device.make_read(0x0101, 1)
        self.device.note_tx(payload, time.perf_counter_ns() // 1000)
        link.write(payload)
        self._push_row("tx", payload, "modbus", "探测：读 0x0101")
        if self._wait_for(lambda: self.device.stats.modbus_responses > before, 0.40):
            found = "modbus"
            detail = "收到合法 Modbus 响应（CRC 校验通过）"
            # 再试一次「回波全套」：0x0123 起连续 6 个寄存器能读，就用信息量更大的方案
            before2 = self.device.stats.modbus_responses
            echo_req = self.device.make_read(0x0123, 6)
            self.device.note_tx(echo_req, time.perf_counter_ns() // 1000)
            link.write(echo_req)
            self._push_row("tx", echo_req, "modbus", "探测：读 0x0123 ×6")
            if self._wait_for(
                    lambda: self.device.stats.modbus_responses > before2, 0.40):
                self.device.configure(profile="echoes")
                detail += "；0x0123 起 6 个回波寄存器可读 → 用「回波全套」"
            else:
                self.device.configure(profile="realtime")

        # ---- 2) UART 触发：敲几下 ----
        if found is None:
            self.device.set_protocol("uart")
            before = self.device.stats.uart_frames
            for _ in range(4):
                link.trigger(self.trigger_method)
                self._push_row("tx", b"\x00", "uart", "探测：触发脉冲")
                if self._wait_for(
                        lambda: self.device.stats.uart_frames > before, 0.25):
                    found = "uart"
                    detail = "收到 0xFF 帧头的 4 字节测距帧"
                    break
                time.sleep(0.05)

        if found == "uart":
            self.mode = "uart"
        elif found == "modbus":
            self.mode = "modbus"
        else:
            self.mode = "listen"
            detail = ("没收到任何合法帧。检查：① TX/RX 是否交叉；② 波特率是否 115200；"
                      "③ UART 款需要用触发脉冲（可试 RTS/DTR）；④ 供电 5V")
        self.device.set_protocol(protocol_for_mode(
            "both" if self.mode == "listen" else self.mode))

        self._next_action_us = time.perf_counter_ns() // 1000
        with self._lock:
            self.probe = {
                "status": "done" if found else "failed",
                "protocol": found,
                "detail": detail,
                "at": time.time(),
            }

    @staticmethod
    def _wait_for(pred, timeout_s: float) -> bool:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if pred():
                return True
            time.sleep(0.004)
        return bool(pred())

    # ---------------------------- 下行指令 ----------------------------
    def send_raw(self, data: bytes, note: str = "") -> bool:
        link = self.link
        if link is None:
            return False
        try:
            n = link.write(data)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"写串口失败: {exc}"
            return False
        self._push_row("tx", data, "modbus", note or "自定义帧")
        return n > 0

    def trigger_now(self) -> bool:
        link = self.link
        if link is None:
            return False
        n = link.trigger(self.trigger_method)
        if n:
            self._push_row("tx", b"\x00", "uart", f"手动触发（{self.trigger_method}）")
        return n > 0

    def read_registers(self, reg: int, count: int = 1) -> Dict[str, Any]:
        if self.link is None:
            return {"ok": False, "error": "未连接"}
        payload = self.device.make_read(reg, count)
        self._send_request(payload, f"读 0x{reg:04X} ×{count}", manual=True)
        return {"ok": True, "tx": payload.hex(" ").upper()}

    def write_register(self, reg: int, value: int) -> Dict[str, Any]:
        if self.link is None:
            return {"ok": False, "error": "未连接"}
        payload = self.device.make_write(reg, value)
        self._send_request(payload, f"写 0x{reg:04X} = 0x{value:04X}", manual=True)

        out: Dict[str, Any] = {"ok": True, "tx": payload.hex(" ").upper()}
        if reg == REG_BAUD:
            baud = BAUD_CODES.get(value & 0xFFFF)
            if baud and not self.simulate:
                # 模组已经换波特率了，本端等回显后跟着切，否则接下来全是乱码
                threading.Timer(0.35, self._rebaud, args=(baud,)).start()
                out["note"] = f"已通知模组切到 {baud}bps，本端 0.35s 后跟随切换"
        elif reg == REG_SLEEP and value:
            out["note"] = "已让模组休眠；发一次触发脉冲即可唤醒"
        return out

    def _rebaud(self, baud: int) -> None:
        link = self.link
        if link is None:
            return
        try:
            link.set_baud(baud)
            self._push_row("tx", b"", "modbus", f"本端波特率 -> {baud}")
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"切换波特率失败: {exc}"

    def _push_row(self, direction: str, payload: bytes, kind: str,
                  note: str) -> None:
        with self._lock:
            self.frame_total += 1
            self.frames.append((self.frame_total, {
                "n": self.frame_total,
                "dir": direction,
                "kind": kind,
                "hex": payload.hex(" ").upper(),
                "note": note,
                "t": time.time(),
            }))

    # ---------------------------- 取数据 ----------------------------
    def collect(self, cursor: int) -> Tuple[int, List[dict], Optional[str]]:
        with self._lock:
            base = self.total - len(self.samples)
            if cursor < base:
                data = [s.to_wire() for s in self.samples]
                return self.total, data, "resync"
            if cursor >= self.total:
                return cursor, [], None
            start = cursor - base
            return self.total, [self.samples[i].to_wire()
                                for i in range(start, len(self.samples))], None

    def initial_cursor(self, backfill: int = 200) -> int:
        with self._lock:
            return max(0, self.total - min(backfill, len(self.samples)))

    def stats_dict(self) -> Dict[str, Any]:
        with self._lock:
            d = self.device.stats.to_dict()
            d["rate"] = round(self.rate, 2)
            d["connected"] = self.connected
            d["mode"] = self.mode
            d["simulate"] = self.simulate
            d["intervalMs"] = round(self.effective_interval_us() / 1000.0, 1)
            d["trigger"] = self.trigger_method
            d["profile"] = self.device.profile
            if self.link is not None:
                d["link"] = self.link.info()
            else:
                d["link"] = None
            if self.last_error:
                d["error"] = self.last_error
            return d

    def state_dict(self) -> Dict[str, Any]:
        with self._lock:
            snap = self.device.snapshot()
            snap["stats"] = self.stats_dict()
            snap["probe"] = dict(self.probe)
            snap["serverTime"] = time.time()
            snap["uptime"] = time.time() - self.started_at
            snap["profiles"] = {
                k: {"label": v["label"], "minPeriodUs": v["min_period_us"]}
                for k, v in POLL_PROFILES.items()
            }
            snap["baudCodes"] = {str(k): v for k, v in BAUD_CODES.items()}
            snap["regNames"] = {str(k): v for k, v in REG_NAMES.items()}
            last = self.device.last_sample
            if last is not None:
                snap["lastSample"] = last.to_wire()
            return snap

    def raw_frames(self, cursor: int, limit: int = 200) -> Dict[str, Any]:
        with self._lock:
            out = []
            for cur, row in self.frames:
                if cur <= cursor:
                    continue
                out.append(row)
                if len(out) >= limit:
                    break
            return {"cursor": self.frame_total, "frames": out}


# ==========================================================================
# HTTP 服务
# ==========================================================================
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    hub: Hub = None          # 由 main() 注入
    server_version = "DypWebDebugger/1.0"

    def log_message(self, fmt: str, *args) -> None:
        if self.server.verbose:  # type: ignore[attr-defined]
            super().log_message(fmt, *args)

    def _json(self, obj: Any, status: int = 200) -> None:
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self) -> Dict[str, Any]:
        n = int(self.headers.get("Content-Length") or 0)
        if n <= 0:
            return {}
        try:
            return json.loads(self.rfile.read(n).decode("utf-8"))
        except Exception:
            return {}

    # ------------------------------ GET ------------------------------
    def do_GET(self) -> None:  # noqa: N802
        u = urlparse(self.path)
        path = unquote(u.path)
        q = parse_qs(u.query)

        if path == "/api/stream":
            self._stream()
            return
        if path == "/api/ports":
            self._json({"ok": True, "ports": list_ports()})
            return
        if path == "/api/state":
            self._json(self.hub.state_dict())
            return
        if path == "/api/raw":
            cur = int(q.get("cursor", ["0"])[0] or 0)
            lim = min(1000, max(1, int(q.get("limit", ["200"])[0] or 200)))
            self._json(self.hub.raw_frames(cur, lim))
            return
        if path == "/favicon.ico":
            self.send_response(204)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return

        self._serve_static(path)

    def _serve_static(self, path: str) -> None:
        rel = "index.html" if path in ("/", "") else path.lstrip("/")
        if rel.startswith("static/"):
            rel = rel[len("static/"):]
        target = (STATIC / rel).resolve()
        try:
            target.relative_to(STATIC.resolve())
        except ValueError:
            self._json({"ok": False, "error": "非法路径"}, 400)
            return
        if not target.is_file():
            self._json({"ok": False, "error": f"找不到 {rel}"}, 404)
            return
        ctype = mimetypes.guess_type(str(target))[0] or "application/octet-stream"
        if ctype.startswith("text/") or ctype in ("application/javascript",):
            ctype += "; charset=utf-8"
        data = target.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    # ------------------------------ SSE ------------------------------
    def _stream(self) -> None:
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream; charset=utf-8")
        self.send_header("Cache-Control", "no-cache, no-transform")
        self.send_header("Connection", "keep-alive")
        self.send_header("X-Accel-Buffering", "no")
        self.send_header("Transfer-Encoding", "chunked")
        self.end_headers()

        cursor = self.hub.initial_cursor()
        last_send = 0.0
        last_beat = 0.0
        try:
            self._event({"type": "state", "state": self.hub.state_dict()})
            last_send = last_beat = time.monotonic()

            while True:
                now = time.monotonic()
                cursor, samples, hint = self.hub.collect(cursor)

                if samples:
                    if now - last_send >= PUSH_INTERVAL:
                        msg = {"type": "batch", "samples": samples,
                               "stats": self.hub.stats_dict()}
                        if hint:
                            msg["hint"] = hint
                        self._event(msg)
                        last_send = last_beat = now
                elif now - last_beat >= 0.8:
                    self._event({"type": "idle", "stats": self.hub.stats_dict()})
                    last_beat = now

                time.sleep(0.006)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            self.close_connection = True

    def _event(self, obj: Any) -> None:
        body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
        payload = b"data: " + body + b"\n\n"
        self.wfile.write(b"%X\r\n" % len(payload) + payload + b"\r\n")
        self.wfile.flush()

    # ------------------------------ POST ------------------------------
    def do_POST(self) -> None:  # noqa: N802
        path = urlparse(self.path).path
        body = self._read_json()

        if path == "/api/connect":
            port = (body.get("port") or "").strip() or None
            baud = int(body.get("baud") or 115200)
            simulate = bool(body.get("simulate"))
            res = self.hub.connect(
                port, baud, simulate,
                mode=body.get("mode"),
                interval_ms=int(body["intervalMs"]) if body.get("intervalMs") else None,
                trigger=body.get("trigger"),
            )
            self._json(res)
            return

        if path == "/api/disconnect":
            self.hub.disconnect()
            self._json({"ok": True})
            return

        if path == "/api/probe":
            self._json(self.hub.request_probe())
            return

        if path == "/api/config":
            self._apply_config(body)
            self._json({"ok": True, "config": self.hub.device.config_dict(),
                        "mode": self.hub.mode,
                        "intervalMs": self.hub.effective_interval_us() / 1000.0})
            return

        if path == "/api/command":
            self._json(self._handle_command(body))
            return

        if path == "/api/reset":
            self.hub.device.reset_stats()
            self._json({"ok": True})
            return

        self._json({"ok": False, "error": f"未知接口 {path}"}, 404)

    def _apply_config(self, body: Dict[str, Any]) -> None:
        hub = self.hub
        if "mode" in body and body["mode"] in MODES:
            hub.mode = body["mode"]
            hub._next_action_us = 0
            hub.device.set_protocol(protocol_for_mode(hub.mode))
            if hub.mode == "auto":
                hub.request_probe()
        if "intervalMs" in body:
            hub.interval_ms = max(10, int(body["intervalMs"]))
        if "trigger" in body and body["trigger"] in TRIGGER_METHODS:
            hub.trigger_method = body["trigger"]
        if "profile" in body:
            hub.device.configure(profile=body["profile"])
            hub._next_action_us = 0
        for key, field in (("addr", "addr"), ("rangeMm", "range_mm"),
                           ("blindMm", "blind_mm")):
            if key in body:
                hub.device.configure(**{field: int(body[key])})
        if "thresholdMm" in body:
            hub.device.tracker.configure(threshold_mm=int(body["thresholdMm"]))
        if "median" in body:
            hub.device.tracker.configure(median=int(body["median"]))
        if "emaAlpha" in body:
            hub.device.tracker.configure(ema_alpha=float(body["emaAlpha"]))

    def _handle_command(self, body: Dict[str, Any]) -> Dict[str, Any]:
        hub = self.hub
        cmd = body.get("cmd")
        if not hub.connected and cmd != "reset_stats":
            return {"ok": False, "error": "未连接"}
        try:
            if cmd == "trigger":
                return {"ok": hub.trigger_now()}
            if cmd == "read":
                return hub.read_registers(int(body.get("reg", 0x0101)),
                                          int(body.get("count", 1)))
            if cmd == "write":
                return hub.write_register(int(body.get("reg", 0)),
                                          int(body.get("value", 0)))
            if cmd == "sleep":
                return hub.write_register(REG_SLEEP, 1)
            if cmd == "reset_stats":
                hub.device.reset_stats()
                return {"ok": True}
            if cmd == "raw":
                hexstr = (body.get("hex") or "").replace(" ", "")
                data = bytes.fromhex(hexstr)
                return {"ok": hub.send_raw(data, "自定义帧"), "bytes": len(data)}
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        return {"ok": False, "error": f"未知指令 {cmd}"}


class DebugServer(ThreadingHTTPServer):
    daemon_threads = True
    # Windows 上 SO_REUSEADDR 会让第二个实例「抢」同一个端口并静默共存，
    # 排查起来非常痛苦，所以显式关掉。
    allow_reuse_address = (os.name != "nt")


# ==========================================================================
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="DYP-L08 超声波模组串口实时调试网页",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--port", help="串口号，如 COM7（不填则打开网页后在页面上选）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    ap.add_argument("--simulate", action="store_true", help="不接硬件，用模拟数据")
    ap.add_argument("--mode", default="auto", choices=MODES,
                    help="协议模式：auto=自动探测，uart=触发读数，modbus=寄存器轮询，listen=只听不发")
    ap.add_argument("--interval-ms", type=int, default=50,
                    help="触发/轮询间隔（ms），会被协议下限夹住")
    ap.add_argument("--profile", default="realtime", choices=tuple(POLL_PROFILES),
                    help="Modbus 轮询方案")
    ap.add_argument("--trigger", default="byte", choices=TRIGGER_METHODS,
                    help="UART 触发方式：byte=发0x00，rts/dtr=拉控制线")
    ap.add_argument("--addr", type=int, default=1, help="Modbus 从机地址")
    ap.add_argument("--range-mm", type=int, default=10000, help="量程，用于判超量程")
    ap.add_argument("--blind-mm", type=int, default=50, help="盲区，用于判盲区")
    ap.add_argument("--threshold-mm", type=int, default=0,
                    help="报警阈值（mm），0=不报警")
    ap.add_argument("--ema-alpha", type=float, default=0.3,
                    help="距离一阶平滑系数，1=关（只影响「滤波」那条线，原始值不变）")
    ap.add_argument("--http-port", type=int, default=8120, help="网页端口")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址")
    ap.add_argument("--open", action="store_true", help="启动后自动打开浏览器")
    ap.add_argument("--verbose", action="store_true", help="打印 HTTP 访问日志")
    return ap


def main() -> int:
    args = build_parser().parse_args()

    hub = Hub(args)
    Handler.hub = hub

    try:
        httpd = DebugServer((args.host, args.http_port), Handler)
    except OSError as exc:
        print(f"[错误] 端口 {args.http_port} 用不了：{exc}")
        print("       换个端口： --http-port 8121（也可能是上一次的服务还没关）")
        return 2
    httpd.verbose = args.verbose  # type: ignore[attr-defined]

    url = f"http://{args.host}:{args.http_port}/"
    print("=" * 66)
    print("  DYP-L08 超声波模组 · 实时调试网页")
    print(f"  打开: {url}")
    print("  协议层: dyp_protocol.py（纯逻辑，可直接迁移 ESP32-S3）")
    print("=" * 66)

    if args.simulate:
        r = hub.connect(None, args.baud, True)
        print(f"  [模拟器] {r.get('mode')} / {r.get('link')}")
    elif args.port:
        r = hub.connect(args.port, args.baud, False)
        state = "已连接" if r.get("ok") else "连接失败: " + str(r.get("error"))
        print(f"  [{args.port}] {state}")
    else:
        print("  未指定 --port，请在网页上选择串口后点「连接」")

    if args.open:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出中…")
    finally:
        hub.disconnect()
        httpd.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
