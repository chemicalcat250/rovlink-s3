# -*- coding: utf-8 -*-
"""WT-DP03 水深水压传感器调试网页 —— 服务端（HTTP 静态页 + SSE 实时推流）。

职责边界（只做搬运和调度，不做解析）：
    wt_dp03_protocol.py  协议解析 / 指令编解码 / 统计      <- 可迁移 ESP32-S3
    wt_dp03_link.py      串口读写 / 模拟器
    server.py            Web 服务（本文件）
    static/*             网页（纯展示，不做任何换单位/换算）

启动：
    uv sync
    uv run python -m depth.server --simulate          # 没有硬件时
    uv run python -m depth.server --port COM7         # 接上传感器后
    uv run python -m depth.server --simulate --open   # 顺便打开浏览器

只用 Python 标准库 + pyserial，不需要 Flask。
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

from .wt_dp03_link import LinkError, list_ports, open_link
from .wt_dp03_protocol import (
    BAUD_DEFAULT, DENSITY_FRESH, DENSITY_SEA, WtDp03Device,
    cmd_calibrate, cmd_enter_config, cmd_exit_config, cmd_ping,
    cmd_query_kfilt, cmd_query_rate, cmd_reset,
    cmd_set_kfilt, cmd_set_rate,
)

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"

SAMPLE_RING = 60000       # 采样环：1Hz 约 16 小时，100Hz 约 10 分钟
FRAME_RING = 500          # 原始行监视器保留条数
PUSH_INTERVAL = 0.04      # SSE 推送节拍，约 25fps
RAW_RING_PER_PUSH = 40    # 每次最多推多少原始行，避免页面积压


# ==========================================================================
# 数据中枢：串口线程 <-> HTTP 线程之间唯一的共享状态
# ==========================================================================
class Hub:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self._lock = threading.RLock()

        self.device = WtDp03Device(
            density=float(args.density),
            auto_zero=bool(args.auto_zero),
        )
        self.link: Any = None
        self._reader: Optional[threading.Thread] = None
        self._running = False
        self._write_lock = threading.Lock()

        self.simulate = bool(args.simulate)
        self.baud = int(args.baud)
        self.port = args.port

        self.samples: List[Dict[str, object]] = []
        self.total = 0
        self.frames: Deque[Tuple[int, Dict[str, Any]]] = deque(maxlen=FRAME_RING)
        self.frame_total = 0
        self._stamps: Deque[float] = deque()
        self.rate = 0.0
        self.last_error: Optional[str] = None
        self.started_at = time.time()

    # ------------------------------ 连接 ------------------------------
    def connect(self, port: Optional[str], baud: int, simulate: bool) -> Dict[str, Any]:
        self.disconnect()
        try:
            link = open_link(port=port, baud=baud, simulate=simulate)
        except Exception as exc:  # noqa: BLE001
            self.last_error = f"{type(exc).__name__}: {exc}"
            return {"ok": False, "error": self.last_error}

        with self._lock:
            self.link = link
            self.port = port
            self.baud = int(baud)
            self.simulate = bool(simulate)
            self.device = WtDp03Device(
                density=self.device.density,
                auto_zero=self.device.auto_zero,
            )
            self.samples.clear()
            self.frames.clear()
            self._stamps.clear()
            # total / frame_total 是 SSE 客户端游标，不能清零，
            # 否则已连着的页面会以为「没有新数据」而永远不动。
            self.rate = 0.0
            self.last_error = None
            self._running = True

        self._reader = threading.Thread(
            target=self._reader_loop, name="wt-dp03-reader", daemon=True)
        self._reader.start()
        return {"ok": True, "link": link.info()}

    def disconnect(self) -> None:
        with self._lock:
            self._running = False
            link = self.link
            self.link = None
        thread = self._reader
        self._reader = None
        if thread is not None and thread.is_alive():
            thread.join(timeout=1.0)
        if link is not None:
            try:
                link.close()
            except Exception:  # noqa: BLE001
                pass

    @property
    def connected(self) -> bool:
        return self.link is not None and self._running

    # ---------------------------- 读线程 ----------------------------
    def _reader_loop(self) -> None:
        while self._running:
            link = self.link
            if link is None:
                break
            try:
                data = link.read()
            except LinkError as exc:
                with self._lock:
                    self.last_error = str(exc)
                break
            except Exception as exc:  # noqa: BLE001 读线程不能死
                with self._lock:
                    self.last_error = f"读串口异常：{exc}"
                time.sleep(0.1)
                continue
            if not data:
                time.sleep(0.002)
                continue

            t_us = time.perf_counter_ns() // 1000
            with self._lock:
                try:
                    res = self.device.feed(data, t_us)
                except Exception:  # noqa: BLE001 解析器绝不能把线程弄死
                    self.last_error = "解析异常：" + traceback.format_exc(limit=2)
                    continue

                for row in res.lines:
                    self._push_row("rx", row.kind, row.text, row.hex, row.note)
                for resp in res.responses:
                    # 协议层只管解析；墙钟时间由服务端补，页面显示响应时刻才准
                    resp.at = time.time()
                for frame in res.frames:
                    self.samples.append(frame.to_wire())
                    self.total += 1
                    self._stamps.append(time.monotonic())

                # 环形裁剪：别用 del[:n] 每帧都做，攒够一批再裁
                if len(self.samples) > SAMPLE_RING + 2048:
                    del self.samples[:len(self.samples) - SAMPLE_RING]

                now = time.monotonic()
                while self._stamps and now - self._stamps[0] > 1.5:
                    self._stamps.popleft()
                if len(self._stamps) >= 2:
                    span = self._stamps[-1] - self._stamps[0]
                    self.rate = ((len(self._stamps) - 1) / span) if span > 1e-6 else 0.0

        with self._lock:
            self._running = False

    # ---------------------------- 下发指令 ----------------------------
    def send(self, payload: bytes, note: str) -> Dict[str, Any]:
        if not self.connected:
            return {"ok": False, "error": "未连接"}
        link = self.link
        if link is None:
            return {"ok": False, "error": "未连接"}
        with self._write_lock:
            try:
                link.write(payload)
            except Exception as exc:  # noqa: BLE001
                self.last_error = f"写串口失败：{exc}"
                return {"ok": False, "error": self.last_error}
            with self._lock:
                self.device.note_tx(payload)
                self._push_row("tx", "command", payload.decode("ascii", "replace").strip(),
                               payload.hex(" ").upper(), note)
        return {"ok": True, "tx": payload.decode("ascii", "replace").strip(), "note": note}

    def command(self, cmd: str, value: Optional[float] = None) -> Dict[str, Any]:
        try:
            if cmd == "ping":
                return self.send(cmd_ping(), "测试 AT")
            if cmd == "cfg":
                return self.send(cmd_enter_config(), "进入配置模式")
            if cmd == "exit":
                return self.send(cmd_exit_config(), "退出配置模式")
            if cmd == "reset":
                return self.send(cmd_reset(), "重启（无返回）")
            if cmd == "init":
                return self.send(cmd_calibrate(), "校准：当前点记为 0 m")
            if cmd == "rrate_get":
                return self.send(cmd_query_rate(), "问询输出周期")
            if cmd == "rrate_set":
                if value is None:
                    return {"ok": False, "error": "缺少周期值"}
                return self.send(cmd_set_rate(int(value)), f"设置周期 {int(value)} ms")
            if cmd == "kfilt_get":
                return self.send(cmd_query_kfilt(), "问询 K 值滤波")
            if cmd == "kfilt_set":
                if value is None:
                    return {"ok": False, "error": "缺少 K 值"}
                return self.send(cmd_set_kfilt(float(value)), f"设置 K 值 {value}")
            if cmd == "raw":
                text = str(value or "")
                if not text:
                    return {"ok": False, "error": "指令为空"}
                payload = text.encode("ascii", "replace")
                if not payload.endswith(b"\n"):
                    payload += b"\r\n"
                return self.send(payload, "自定义指令")
        except ValueError as exc:
            return {"ok": False, "error": str(exc)}
        except Exception as exc:  # noqa: BLE001
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}
        return {"ok": False, "error": f"未知指令 {cmd}"}

    def set_config(self, body: Dict[str, Any]) -> Dict[str, Any]:
        with self._lock:
            density = body.get("density")
            if density is not None:
                d = float(density)
                if d < 900.0 or d > 1100.0:
                    return {"ok": False, "error": "水密度应在 900~1100 kg/m³"}
                self.device.configure(density=d)
            if "autoZero" in body:
                self.device.configure(auto_zero=bool(body["autoZero"]))
            if body.get("zero"):
                if not self.device.set_zero_here():
                    return {"ok": False, "error": "还没有收到数据，无法设零点"}
                # 零点变了，历史曲线上的 rel 值来自旧零点，直接清空让页面重画
                self.samples.clear()
                self._stamps.clear()
                self.rate = 0.0
            return {"ok": True, "config": self.device.snapshot()["config"]}

    # ---------------------------- 原始行 ----------------------------
    def _push_row(self, direction: str, kind: str, text: str, hexstr: str,
                  note: str) -> None:
        with self._lock:
            self.frame_total += 1
            self.frames.append((self.frame_total, {
                "n": self.frame_total,
                "dir": direction,
                "kind": kind,
                "text": text,
                "hex": hexstr,
                "note": note,
                "t": time.time(),
            }))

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

    # ---------------------------- 取数据 ----------------------------
    def collect(self, cursor: int) -> Tuple[int, List[dict], Optional[str]]:
        with self._lock:
            base = self.total - len(self.samples)
            if cursor < base:
                return self.total, list(self.samples), "resync"
            if cursor >= self.total:
                return cursor, [], None
            start = cursor - base
            return self.total, self.samples[start:], None

    def initial_cursor(self, backfill: int = 300) -> int:
        with self._lock:
            return max(0, self.total - min(backfill, len(self.samples)))

    # ---------------------------- 状态 ----------------------------
    def stats_dict(self) -> Dict[str, Any]:
        with self._lock:
            st = self.device.stats.to_dict()
            st.update({
                "rate": round(self.rate, 2),
                "connected": self.connected,
                "simulate": self.simulate,
                "configMode": self.device.config_mode,
                "buffered": len(self.samples),
                "density": round(self.device.density, 1),
                "autoZero": self.device.auto_zero,
                "zeroKpa": (None if self.device.zero_kpa is None
                            else round(self.device.zero_kpa, 5)),
                "link": (self.link.info() if self.link is not None else None),
            })
            if self.last_error:
                st["error"] = self.last_error
            last = self.device.last_frame
            if last is not None:
                st["lastLine"] = last.line
            return st

    def state_dict(self) -> Dict[str, Any]:
        with self._lock:
            snap = self.device.snapshot()
            snap["stats"] = self.stats_dict()
            snap["serverTime"] = time.time()
            snap["uptime"] = time.time() - self.started_at
            snap["samples"] = self.total
            return snap

    def reset_stats(self) -> None:
        with self._lock:
            self.device.reset_stats()


# ==========================================================================
# HTTP 服务
# ==========================================================================
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    hub: Hub = None          # 由 main() 注入
    server_version = "WtDp03WebDebugger/1.0"

    def log_message(self, fmt: str, *args) -> None:
        if getattr(self.server, "verbose", False):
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
        except Exception:  # noqa: BLE001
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
            self._json({"ok": True, "ports": list_ports(),
                        "baudDefault": BAUD_DEFAULT})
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
        if ctype.startswith("text/") or ctype == "application/javascript":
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
                # 注意：只有真正把这一批发出去之后才能推进 cursor。
                # 如果先 cursor=total 再因为 40ms 节流跳过发送，这一批回填就丢了，
                # 页面只能拿到之后的实时帧。
                next_cursor, samples, hint = self.hub.collect(cursor)

                if samples:
                    if now - last_send >= PUSH_INTERVAL:
                        msg: Dict[str, Any] = {
                            "type": "batch",
                            "samples": samples,
                            "stats": self.hub.stats_dict(),
                        }
                        if hint:
                            msg["hint"] = hint
                        self._event(msg)
                        cursor = next_cursor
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
            baud = int(body.get("baud") or BAUD_DEFAULT)
            simulate = bool(body.get("simulate"))
            self._json(self.hub.connect(port, baud, simulate))
            return

        if path == "/api/disconnect":
            self.hub.disconnect()
            self._json({"ok": True})
            return

        if path == "/api/config":
            self._json(self.hub.set_config(body))
            return

        if path == "/api/command":
            cmd = str(body.get("cmd") or "")
            value = body.get("value")
            self._json(self.hub.command(cmd, value))
            return

        if path == "/api/reset":
            self.hub.reset_stats()
            self._json({"ok": True})
            return

        self._json({"ok": False, "error": f"未知接口 {path}"}, 404)


class DebugServer(ThreadingHTTPServer):
    daemon_threads = True
    # Windows 上 SO_REUSEADDR 会让第二个实例悄悄「抢」端口，排查很痛苦
    allow_reuse_address = (os.name != "nt")


# ==========================================================================
def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(
        description="WT-DP03 水深水压传感器串口实时调试网页",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    ap.add_argument("--port", help="串口号，如 COM7（不填则打开网页后在页面上选）")
    ap.add_argument("--baud", type=int, default=BAUD_DEFAULT, help="波特率")
    ap.add_argument("--simulate", action="store_true", help="不接硬件，用模拟数据")
    ap.add_argument("--density", type=float, default=DENSITY_SEA,
                    help=f"水密度 kg/m³，海水 {DENSITY_SEA:.0f}、淡水 {DENSITY_FRESH:.0f}")
    ap.add_argument("--no-auto-zero", dest="auto_zero", action="store_false",
                    help="不以第一帧为水面零点（相对深度不显示）")
    ap.set_defaults(auto_zero=True)
    ap.add_argument("--http-port", type=int, default=8130, help="网页端口")
    ap.add_argument("--host", default="127.0.0.1", help="监听地址")
    ap.add_argument("--open", action="store_true", help="启动后自动打开浏览器")
    ap.add_argument("--verbose", action="store_true", help="打印 HTTP 访问日志")
    return ap


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)

    hub = Hub(args)
    Handler.hub = hub

    try:
        httpd = DebugServer((args.host, args.http_port), Handler)
    except OSError as exc:
        print(f"[错误] 端口 {args.http_port} 用不了：{exc}")
        print("       换个端口： --http-port 8131（也可能是上一次的服务还没关）")
        return 2
    httpd.verbose = args.verbose  # type: ignore[attr-defined]

    url = f"http://{args.host}:{args.http_port}/"
    print("=" * 66)
    print("  WT-DP03 水深水压传感器 · 实时调试网页")
    print(f"  打开: {url}")
    print("  协议层: wt_dp03_protocol.py（纯逻辑，可直接迁移 ESP32-S3）")
    print("=" * 66)

    if args.simulate:
        r = hub.connect(None, args.baud, True)
        print(f"  [模拟器] {r.get('link')}")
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
