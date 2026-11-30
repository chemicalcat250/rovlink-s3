# -*- coding: utf-8 -*-
"""IMU 调试网页的服务端：HTTP 静态页 + SSE 实时推流 + 下行指令转发。

职责边界（只做搬运，不做解析）：
    imu_protocol.py  协议解析 / 物理量换算 / 组帧     <- 可迁移 ESP32-S3
    imu_link.py      串口读写 / 模拟器
    server.py        Web 服务（本文件）
    static/*.html    网页（纯展示）

启动：
    uv run python -m imu.server --port COM8
    uv run python -m imu.server --simulate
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
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import parse_qs, unquote, urlparse

from .imu_link import ImuLink, list_ports, open_link
from .imu_protocol import (
    ImuDevice, cmd_calibrate_imu, cmd_calibrate_mag, cmd_query_version,
    cmd_reset_user_data, cmd_set_algo_type, cmd_set_output_rate,
)

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"

SAMPLE_RING = 30000      # 保留最近约 5 分钟 @100Hz
FRAME_RING = 400         # 原始帧监视器保留的帧数
PUSH_INTERVAL = 0.033    # SSE 推送节拍，约 30fps


# ==========================================================================
# 数据中枢：串口线程 <-> HTTP 线程之间唯一的共享状态
# ==========================================================================
class Hub:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self._lock = threading.RLock()

        self.device = ImuDevice()
        self.device.configure(
            alpha_lowpass_hz=args.alpha_lpf,
            gyro_deadband=args.deadband,
        )

        self.link: Optional[ImuLink] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False

        self.samples: deque = deque(maxlen=SAMPLE_RING)
        self.total = 0                      # 累计样本序号（全局游标）
        self.frames: deque = deque(maxlen=FRAME_RING)
        self.frame_total = 0                # 累计帧序号（全局游标）

        self._stamps: deque = deque()       # 采样到达时刻，用于算帧率
        self.rate = 0.0
        self.last_error: Optional[str] = None
        self.started_at = time.time()

    # ------------------------------ 连接 ------------------------------
    def connect(self, port: Optional[str], baud: int, simulate: bool) -> Dict[str, Any]:
        self.disconnect()
        try:
            # --rate 默认 0 表示「不动模块」，但模拟器得有个默认节拍，
            # 否则会掉到 SimulatorLink 的下限 10Hz，和真机的 100Hz 对不上。
            link = open_link(port=port, baud=baud, simulate=simulate,
                             simulate_rate=self.args.rate or 100)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"{type(exc).__name__}: {exc}"
            return {"ok": False, "error": self.last_error}

        with self._lock:
            self.link = link
            self.device = ImuDevice()
            self.device.configure(
                alpha_lowpass_hz=self.args.alpha_lpf,
                gyro_deadband=self.args.deadband,
            )
            self.samples.clear()
            self.frames.clear()
            self._stamps.clear()
            self.total = 0
            self.frame_total = 0
            self.rate = 0.0
            self.last_error = None
            self._running = True

        self._thread = threading.Thread(target=self._reader_loop, name="imu-reader", daemon=True)
        self._thread.start()

        # 连上就问一次版本号，顺手把输出频率设成想要的
        self.send(cmd_query_version(), note="请求固件版本")
        if self.args.rate:
            self.send(cmd_set_output_rate(self.args.rate), note=f"设输出频率 {self.args.rate}Hz")
        return {"ok": True, "link": link.info()}

    def disconnect(self) -> None:
        with self._lock:
            self._running = False
            link, self.link = self.link, None
        th = self._thread
        if th is not None and th.is_alive():
            th.join(timeout=1.0)
        self._thread = None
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
                # 空转保护：串口被拔掉时 read() 会立刻返回空，不能忙等
                time.sleep(0.002)
                continue

            t_us = time.perf_counter_ns() // 1000
            try:
                res = self.device.feed(data, t_us)
            except Exception:  # noqa: BLE001  解析器绝不能把线程弄死
                self.last_error = "解析异常: " + traceback.format_exc(limit=2)
                continue

            if not res.frames and not res.samples:
                continue

            now = time.monotonic()
            with self._lock:
                for f in res.frames:
                    self.frame_total += 1
                    self.frames.append((self.frame_total, f))
                for s in res.samples:
                    self.samples.append(s)
                    self.total += 1
                    self._stamps.append(now)

                # 只保留最近 1.5s 的到达时刻用来算帧率
                while self._stamps and now - self._stamps[0] > 1.5:
                    self._stamps.popleft()
                if len(self._stamps) >= 2:
                    span = self._stamps[-1] - self._stamps[0]
                    self.rate = (len(self._stamps) - 1) / span if span > 1e-6 else 0.0

    # ---------------------------- 下行指令 ----------------------------
    def send(self, data: bytes, note: str = "") -> bool:
        link = self.link
        if link is None:
            return False
        try:
            n = link.write(data)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"写串口失败: {exc}"
            return False
        # 把下行帧也放进监视器，方便对照
        with self._lock:
            self.frame_total += 1
            self.frames.append((self.frame_total, _TxFrame(data, note)))
        return n > 0

    # ---------------------------- 取数据 ----------------------------
    def collect(self, cursor: int) -> Tuple[int, List[dict], Optional[str]]:
        """返回 (新游标, 新样本, 状态提示)。"""
        with self._lock:
            base = self.total - len(self.samples)
            if cursor < base:
                # 客户端落后太多（切后台/暂停太久），直接给最近一段
                data = [s.to_wire() for s in self.samples]
                return self.total, data, "resync"
            if cursor >= self.total:
                return cursor, [], None
            start = cursor - base
            data = [self.samples[i].to_wire() for i in range(start, len(self.samples))]
            return self.total, data, None

    def initial_cursor(self, backfill: int = 200) -> int:
        """新连接从哪里开始取：只补最近 2 秒左右，别把几万条历史一次灌过去。"""
        with self._lock:
            return max(0, self.total - min(backfill, len(self.samples)))

    def stats_dict(self) -> Dict[str, Any]:
        with self._lock:
            d = self.device.stats.to_dict()
            d["rate"] = round(self.rate, 2)
            d["config"] = self.device.config_dict()
            d["connected"] = self.connected
            d["version"] = None if self.device.version is None else str(self.device.version)
            if self.device.calib_status is not None:
                d["calibStatus"] = {
                    "func": self.device.calib_status.func,
                    "success": self.device.calib_status.success,
                }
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
            snap["serverTime"] = time.time()
            snap["uptime"] = time.time() - self.started_at
            return snap

    def raw_frames(self, cursor: int, limit: int = 200) -> Dict[str, Any]:
        with self._lock:
            out = []
            for cur, f in self.frames:
                if cur <= cursor:
                    continue
                out.append(_frame_row(cur, f))
                if len(out) >= limit:
                    break
            return {"cursor": self.frame_total, "frames": out}


class _TxFrame:
    """一个「下行帧」的壳子，让监视器里能区分收/发。"""

    __slots__ = ("func", "length", "raw", "t_us", "dir", "note")

    def __init__(self, raw: bytes, note: str) -> None:
        self.func = raw[3] if len(raw) > 3 else 0
        self.length = raw[2] if len(raw) > 2 else len(raw)
        self.raw = raw
        self.t_us = 0
        self.dir = "tx"
        self.note = note


def _frame_row(cur: int, f: Any) -> Dict[str, Any]:
    if isinstance(f, _TxFrame):
        return {
            "n": cur, "func": f.func, "len": f.length,
            "hex": f.raw.hex(" ").upper(), "dir": "tx", "note": f.note,
        }
    return {
        "n": cur, "func": f.func, "len": f.length,
        "hex": f.raw.hex(" ").upper(), "dir": "rx", "note": f.name,
    }


# ==========================================================================
# HTTP 服务
# ==========================================================================
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    hub: Hub = None          # 由 main() 注入
    server_version = "ImuWebDebugger/1.0"

    # ------------------------------ 工具 ------------------------------
    def log_message(self, fmt: str, *args) -> None:  # 安静点，别刷屏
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
                        msg = {
                            "type": "batch",
                            "samples": samples,
                            "stats": self.hub.stats_dict(),
                        }
                        if hint:
                            msg["hint"] = hint
                        self._event(msg)
                        last_send = last_beat = now
                elif now - last_beat >= 0.8:
                    # 没数据也要发心跳，前端才知道「连着但没帧」
                    self._event({"type": "idle", "stats": self.hub.stats_dict()})
                    last_beat = now

                time.sleep(0.006)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            self.close_connection = True

    def _event(self, obj: Any) -> None:
        # SSE 必须是「data: <一行 JSON>」+ 空行；chunked 保证长连接边写边到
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
            res = self.hub.connect(port, baud, simulate)
            self._json(res)
            return

        if path == "/api/disconnect":
            self.hub.disconnect()
            self._json({"ok": True})
            return

        if path == "/api/config":
            if "alphaLowpassHz" in body:
                self.hub.device.configure(alpha_lowpass_hz=float(body["alphaLowpassHz"]))
            if "gyroDeadband" in body:
                self.hub.device.configure(gyro_deadband=float(body["gyroDeadband"]))
            if "maxAlphaDt" in body:
                self.hub.device.configure(max_alpha_dt=float(body["maxAlphaDt"]))
            self._json({"ok": True, "config": self.hub.device.config_dict()})
            return

        if path == "/api/command":
            self._json(self._handle_command(body))
            return

        if path == "/api/bias":
            act = body.get("action")
            if act == "calibrate":
                n = int(body.get("samples") or 200)
                self.hub.device.start_bias_calibration(n)
                self._json({"ok": True, "calibrating": True, "samples": n})
            elif act == "clear":
                self.hub.device.estimator.clear_bias()
                self._json({"ok": True, "bias": [0.0, 0.0, 0.0]})
            else:
                self._json({"ok": False, "error": "未知 action"})
            return

        if path == "/api/reset":
            with self.hub._lock:
                self.hub.device.stats = type(self.hub.device.stats)()
                self.hub.device.decoder.stats = self.hub.device.stats
            self._json({"ok": True})
            return

        self._json({"ok": False, "error": f"未知接口 {path}"}, 404)

    def _handle_command(self, body: Dict[str, Any]) -> Dict[str, Any]:
        cmd = body.get("cmd")
        if not self.hub.connected:
            return {"ok": False, "error": "未连接"}
        try:
            if cmd == "query_version":
                ok = self.hub.send(cmd_query_version(), "请求固件版本")
                return {"ok": ok}
            if cmd == "set_rate":
                hz = int(body.get("value") or 100)
                ok = self.hub.send(cmd_set_output_rate(hz), f"设输出频率 {hz}Hz")
                return {"ok": ok, "hz": hz}
            if cmd == "set_algo":
                algo = int(body.get("value") or 9)
                ok = self.hub.send(cmd_set_algo_type(algo), f"设算法类型 {algo}")
                return {"ok": ok}
            if cmd == "calib_imu":
                ok = self.hub.send(cmd_calibrate_imu(True), "校准 IMU（厂家）")
                return {"ok": ok}
            if cmd == "calib_mag":
                ok = self.hub.send(cmd_calibrate_mag(True), "校准磁力计")
                return {"ok": ok}
            if cmd == "reset_user":
                ok = self.hub.send(cmd_reset_user_data(), "重置用户数据")
                return {"ok": ok}
            if cmd == "raw":
                # 用户手输十六进制，直接下发（排查用）
                hexstr = (body.get("hex") or "").replace(" ", "")
                data = bytes.fromhex(hexstr)
                ok = self.hub.send(data, "自定义帧")
                return {"ok": ok, "bytes": len(data)}
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": str(exc)}
        return {"ok": False, "error": f"未知指令 {cmd}"}


class DebugServer(ThreadingHTTPServer):
    daemon_threads = True
    # Windows 上 SO_REUSEADDR 会允许第二个进程「抢」同一个端口，两个实例静默
    # 并存、旧的那个继续应答，排查起来极其痛苦。这里显式关掉，让重复启动直接报错。
    allow_reuse_address = (os.name != "nt")


# ==========================================================================
def main() -> int:
    ap = argparse.ArgumentParser(
        description="九轴 IMU 串口实时调试网页",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--port", help="串口号，如 COM8（不填则打开网页后在页面上选）")
    ap.add_argument("--baud", type=int, default=115200, help="波特率")
    ap.add_argument("--simulate", action="store_true", help="不接硬件，用模拟数据")
    ap.add_argument("--http-port", type=int, default=8100, help="网页端口")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址")
    ap.add_argument("--rate", type=int, default=0, help="连上后自动下发输出频率(Hz)，0=不动")
    ap.add_argument("--alpha-lpf", type=float, default=0.0, help="角加速度低通截止(Hz)，0=关")
    ap.add_argument("--deadband", type=float, default=0.0, help="角速度静止死区(rad/s)")
    ap.add_argument("--open", action="store_true", help="启动后自动打开浏览器")
    ap.add_argument("--verbose", action="store_true", help="打印 HTTP 访问日志")
    args = ap.parse_args()

    hub = Hub(args)
    Handler.hub = hub

    try:
        httpd = DebugServer((args.host, args.http_port), Handler)
    except OSError as exc:
        print(f"[错误] 端口 {args.http_port} 用不了：{exc}")
        print("       换个端口： --http-port 8101（也可能是上一次的服务还没关）")
        return 2
    httpd.verbose = args.verbose  # type: ignore[attr-defined]

    url = f"http://{args.host}:{args.http_port}/"
    print("=" * 62)
    print("  IMU 实时调试网页")
    print(f"  打开: {url}")
    print(f"  协议层: imu_protocol.py（可迁移 ESP32-S3）")
    print("=" * 62)

    if args.simulate:
        r = hub.connect(None, args.baud, True)
        print(f"  [模拟器] {r}")
    elif args.port:
        r = hub.connect(args.port, args.baud, False)
        print(f"  [{args.port}] {'已连接' if r.get('ok') else '连接失败: ' + str(r.get('error'))}")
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
