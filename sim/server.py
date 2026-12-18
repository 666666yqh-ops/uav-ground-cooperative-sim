"""地面站 HTTP 服务：静态页面 + JSON 状态接口 + 实时仿真驱动线程（仅标准库）。"""

import json
import os
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from .session import DT, SimSession

WEB_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "web")

_CONTENT_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
}


class _Handler(BaseHTTPRequestHandler):
    server_version = "NUEDC2026Sim/1.0"
    protocol_version = "HTTP/1.1"

    # 由 server 注入
    session: SimSession = None
    lock: threading.Lock = None
    driver = None

    def log_message(self, fmt, *args):
        pass

    # ------------------------------------------------------------------ 响应工具
    def _send(self, code, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _json(self, obj, code=200):
        data = json.dumps(obj, ensure_ascii=False, allow_nan=False).encode("utf-8")
        self._send(code, data, "application/json; charset=utf-8")

    # ------------------------------------------------------------------ GET
    def do_GET(self):
        path = urlparse(self.path).path
        if path in ("/", "/index.html"):
            return self._static("index.html")
        if path in ("/app.js", "/style.css"):
            return self._static(path.lstrip("/"))
        if path == "/api/meta":
            with self.lock:
                meta = self.session.meta()
            return self._json(meta)
        if path == "/api/state":
            with self.lock:
                snap = self.session.snapshot()
            return self._json(snap)
        if path == "/favicon.ico":
            return self._send(204, b"", "image/x-icon")
        return self._send(404, b"not found", "text/plain; charset=utf-8")

    def _static(self, name):
        fp = os.path.join(WEB_DIR, name)
        if not os.path.isfile(fp):
            return self._send(404, b"not found", "text/plain; charset=utf-8")
        with open(fp, "rb") as f:
            data = f.read()
        ctype = _CONTENT_TYPES.get(os.path.splitext(name)[1], "application/octet-stream")
        return self._send(200, data, ctype)

    # ------------------------------------------------------------------ POST
    def do_POST(self):
        path = urlparse(self.path).path
        if path != "/api/control":
            return self._send(404, b"not found", "text/plain; charset=utf-8")
        try:
            n = int(self.headers.get("Content-Length", "0") or 0)
            body = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
        except Exception:
            return self._json({"ok": False, "error": "bad json"}, 400)

        action = body.get("action")
        try:
            with self.lock:
                sess = self.session
                if action == "start":
                    sess.start()
                elif action == "reset":
                    sess.reset(task=body.get("task") or None)
                    if self.driver is not None:
                        self.driver.accum = 0.0
                elif action == "pause":
                    sess.paused = True
                elif action == "resume":
                    sess.paused = False
                elif action == "speed":
                    v = float(body.get("value", 1.0))
                    sess.speed = max(0.1, min(v, 8.0))
                elif action == "step":
                    # 单步推进 0.5s 仿真时间（暂停时调试用）
                    sess.paused = True
                    for _ in range(int(0.5 / DT)):
                        sess.step()
                else:
                    return self._json({"ok": False, "error": "unknown action"}, 400)
        except Exception as e:  # pragma: no cover
            return self._json({"ok": False, "error": str(e)}, 400)
        return self._json({"ok": True})


class _Driver(threading.Thread):
    """按真实时间 × 倍速 推进仿真。"""

    def __init__(self, session, lock):
        super().__init__(daemon=True)
        self.session = session
        self.lock = lock
        self.accum = 0.0
        self.stop_flag = False

    def run(self):
        last = time.perf_counter()
        while not self.stop_flag:
            now = time.perf_counter()
            real_dt = min(now - last, 0.2)
            last = now
            with self.lock:
                sess = self.session
                if sess.world.started and not sess.paused and not sess.finished:
                    self.accum += real_dt * sess.speed
                    n = int(self.accum / DT)
                    n = min(n, 6000)
                    if n > 0:
                        self.accum -= n * DT
                        for _ in range(n):
                            sess.step()
                            if sess.finished:
                                break
                else:
                    self.accum = 0.0
            time.sleep(0.002)


class GroundStationServer:
    def __init__(self, session: SimSession, host="127.0.0.1", port=8765, autostart=False):
        self.session = session
        self.host = host
        self.port = port
        self.lock = threading.RLock()
        self.driver = _Driver(session, self.lock)
        self.autostart = autostart
        self.httpd = None

    def _make_server(self):
        handler = type("BoundHandler", (_Handler,), {
            "session": self.session, "lock": self.lock, "driver": self.driver,
        })
        last_err = None
        for p in range(self.port, self.port + 20):
            try:
                return ThreadingHTTPServer((self.host, p), handler), p
            except OSError as e:  # 端口占用则顺延
                last_err = e
        raise last_err

    def serve(self, open_browser=True):
        self.httpd, port = self._make_server()
        url = "http://%s:%d/" % (self.host, port)
        self.driver.start()
        if self.autostart:
            self.session.start()
        print("=" * 70)
        print("陆空协同无人机系统 · 仿真地面站已启动")
        print("  任务: %s | 控制器: %s | 感知: %s | 倍速: %.2gx"
              % (self.session.task, self.session._controller_name,
                 self.session.perception_mode, self.session.speed))
        print("  地面站地址: %s   （Ctrl+C 退出）" % url)
        print("=" * 70)
        if open_browser:
            threading.Timer(0.4, lambda: webbrowser.open(url)).start()
        try:
            self.httpd.serve_forever(poll_interval=0.2)
        except KeyboardInterrupt:
            print("\n正在退出仿真地面站…")
        finally:
            self.driver.stop_flag = True
            self.httpd.shutdown()
            self.httpd.server_close()
