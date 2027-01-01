# SPDX-License-Identifier: Apache-2.0
"""Small loopback HTTP adapter. HTTP workers never operate on the SQLite connection."""
from concurrent.futures import Future, TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from itertools import count
import json
from pathlib import Path
from queue import Empty, Full, PriorityQueue
import threading
import time
from urllib.parse import parse_qs, unquote, urlsplit


STATIC = Path(__file__).with_name("static")
ASSETS = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
          "/scene.js": ("scene.js", "text/javascript"),
          "/map.js": ("map.js", "text/javascript"), "/style.css": ("style.css", "text/css")}
POST = {"claim", "heartbeat", "release", "teleop", "command", "inject"}


def encode(obj):
    return json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(",", ":")).encode()


class Request(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def send_body(self, data, mime="application/json", code=200):
        self.send_response(code)
        self.send_header("Content-Type", mime + ("" if mime == "image/png" else "; charset=utf-8"))
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy",
                         "default-src 'self'; img-src 'self' data:; frame-ancestors 'none'; "
                         "object-src 'none'; base-uri 'none'")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        try:
            host = self.headers.get("Host")
            origin = self.headers.get("Origin")
            if host not in self.server.hosts or (origin and origin != self.server.scheme + "://" + host):
                raise PermissionError("로컬 화면에서만 사용할 수 있습니다.")
            session = self.server.credentials(self.connection, self.headers.get("X-HN-Session", ""))
            path = urlsplit(self.path).path
            if self.command == "POST":
                if not path.startswith("/api/") or path[5:] not in self.server.post_actions:
                    raise LookupError
                # Browsers cannot submit cross-origin forms or simple requests.
                if self.headers.get_content_type() != "application/json" or not origin:
                    raise PermissionError("같은 출처의 JSON 요청만 받습니다.")
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 131072:
                    raise ValueError("요청 크기 오류")
                body = json.loads(self.rfile.read(length))
                encode(body)  # Reject NaN and infinity, including 1e999.
                op = path[5:]
            elif path in self.server.assets:
                return self.send_body(*self.server.assets[path])
            elif path == "/api/state":
                op, body = "state", None
            elif path == "/api/events":
                cursor = parse_qs(urlsplit(self.path).query).get("after", ["0"])[0]
                op, body = "events", int(cursor)
            elif path.startswith("/api/report/"):
                op, body = "report", unquote(path[12:])
            else:
                raise LookupError
            result = self.server.call(op, session, body)
            self.send_body(result)
        except PermissionError as exc:
            self.send_body(encode({"error": str(exc)}), code=403)
        except (LookupError, TypeError, ValueError, OverflowError, RecursionError) as exc:
            self.send_body(encode({"error": str(exc) or "요청 형식을 확인하세요."}), code=400)
        except (TimeoutError, Full):
            self.send_body(encode({"error": "응답 지연. 같은 요청 ID로 다시 확인하세요."}), code=503)
        except (BrokenPipeError, ConnectionResetError):
            pass

    do_POST = do_GET


class Server(ThreadingHTTPServer):
    daemon_threads = True
    response_timeout = 4.
    scheme = "http"
    post_actions = POST

    def __init__(self, gateway, campus, port, synthetic):
        self.gateway = gateway
        self.pending, self.serial = PriorityQueue(128), count()
        self.assets = {path: ((STATIC / file).read_bytes(), mime) for path, (file, mime) in ASSETS.items()}
        self.assets["/map.png"] = campus.png(), "image/png"
        self.assets["/api/map"] = encode(dict(campus.metadata(), synthetic=synthetic, mode=gateway.mode)), "application/json"
        super().__init__(("127.0.0.1", port), Request)
        self.hosts = {f"{name}:{self.server_port}" for name in ("127.0.0.1", "localhost")}

    def credentials(self, connection, token):
        return token

    def call(self, op, token, body):
        action = body.get("action") if op == "command" and isinstance(body, dict) else None
        if action == "stop" or op == "revoke":
            priority = 0
        elif op == "release" or action in ("pause", "cancel") or (
                op == "teleop" and isinstance(body, dict) and body.get("pressed") is False):
            priority = 1
        else:
            priority = 2
            # Keep room for withdrawal even if routine requests have backed up.
            if self.pending.qsize() >= 96:
                raise Full
        future = Future()
        self.pending.put_nowait((priority, next(self.serial), future, op, token, body))
        try:
            return future.result(timeout=self.response_timeout)
        except TimeoutError:
            if priority == 2:
                future.cancel()
            raise

    def _dispatch(self, job):
        _, _, future, op, token, body = job
        if future.set_running_or_notify_cancel():
            try:
                future.set_result(encode(self.gateway.handle(op, token, body)))
            except (LookupError, TypeError, ValueError, OverflowError, PermissionError) as exc:
                future.set_exception(exc)

    def run(self, stopped):
        threading.Thread(target=self.serve_forever, args=(.025,), daemon=True).start()
        deadline = time.monotonic()
        try:
            while not stopped.is_set():
                try:
                    job = self.pending.get(timeout=max(0, deadline - time.monotonic()))
                except Empty:
                    job = None
                if job is not None and job[0] < 2:
                    # A stop waiting behind a slow operation precedes the next
                    # movement tick, including when a browser already timed out.
                    self._dispatch(job)
                    continue
                now = time.monotonic()
                if now >= deadline:
                    # Never catch up lost wall time by replaying past motion.
                    deadline = now + self.gateway.period
                    for _ in range(self.gateway.speed):
                        self.gateway.tick(self.gateway.period)
                    # A full-period tick can leave an HTTP request waiting.
                    # Service one now instead of pulling it out of the queue
                    # and making it wait through another tick. The priority
                    # queue still delivers stop and withdrawal first.
                    if job is None and not stopped.is_set():
                        try:
                            job = self.pending.get_nowait()
                        except Empty:
                            continue
                if job is not None:
                    self._dispatch(job)
        finally:
            self.shutdown()
            self.server_close()
