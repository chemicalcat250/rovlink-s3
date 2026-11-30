"""Run all three sensor debugger views on one local HTTP server."""

import argparse
import threading
import webbrowser
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from urllib.parse import urlsplit

from imu import server as imu
from depth import server as depth
from ultrasonic import server as ultrasonic


VIEWS = {"imu": imu.Handler, "depth": depth.Handler, "ultrasonic": ultrasonic.Handler}


class Handler(imu.Handler, ultrasonic.Handler):
    @property
    def hub(self):
        return self.server.hubs[self.sensor]

    @property
    def routes(self):
        return VIEWS[self.sensor]

    def select_view(self):
        path = urlsplit(self.path).path
        for sensor in self.server.hubs:
            prefix = "/" + sensor
            if path == prefix + "/" or path.startswith(prefix + "/"):
                self.sensor = sensor
                self.path = self.path[len(prefix):]
                return True
        return False

    def do_GET(self):
        path = urlsplit(self.path).path
        if path == "/" or path.removeprefix("/") in VIEWS:
            target = "/imu/" if path == "/" else path + "/"
            self.send_response(302)
            self.send_header("Location", target)
            self.send_header("Content-Length", "0")
            self.end_headers()
        elif self.select_view():
            self.routes.do_GET(self)
        else:
            self.send_error(404)

    def do_POST(self):
        if not self.select_view():
            self.send_error(404)
            return
        path = urlsplit(self.path).path
        if path == "/api/connect":
            with self.server.connection_lock:
                for other, hub in self.server.hubs.items():
                    if other != self.sensor:
                        hub.disconnect()
                self.routes.do_POST(self)
        elif path == "/api/disconnect":
            with self.server.connection_lock:
                self.routes.do_POST(self)
        else:
            self.routes.do_POST(self)

    def _handle_command(self, body):
        return self.routes._handle_command(self, body)

    def _serve_static(self, path):
        self.routes._serve_static(self, path)

    def _stream(self):
        self.routes._stream(self)

    def _event(self, value):
        self.routes._event(self, value)


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(self, port):
        self.verbose = False
        self.connection_lock = threading.Lock()
        self.hubs = {
            "imu": imu.Hub(SimpleNamespace(rate=0, alpha_lpf=0.0, deadband=0.0)),
            "depth": depth.Hub(depth.build_parser().parse_args([])),
            "ultrasonic": ultrasonic.Hub(ultrasonic.build_parser().parse_args([])),
        }
        super().__init__(("127.0.0.1", port), Handler)


def main():
    parser = argparse.ArgumentParser(description="Yabo + water-depth + ultrasonic debugger")
    parser.add_argument("--port", type=int, default=8100, help="local HTTP port")
    parser.add_argument("--open", action="store_true", help="open the dashboard")
    args = parser.parse_args()
    with Server(args.port) as server:
        url = f"http://127.0.0.1:{server.server_port}/"
        print(url, flush=True)
        if args.open:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            for hub in server.hubs.values():
                hub.disconnect()


if __name__ == "__main__":
    main()
