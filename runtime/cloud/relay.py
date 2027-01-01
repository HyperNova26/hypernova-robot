# SPDX-License-Identifier: Apache-2.0
"""TLS rendezvous for one MOCK robot and one laptop. No ROS, storage or motion authority."""
import argparse
import asyncio
from contextlib import suppress
from dataclasses import dataclass, field
import json
from pathlib import Path
import re
import secrets
import ssl
from urllib.parse import urlsplit

from aiohttp import web, WSMsgType

from common import OPERATIONS, read_key


HERE = Path(__file__).resolve().parent
WEB = HERE.parents[1] / "ros_pkgs/hn_gateway/hn_gateway/static"
NETWORK_ERRORS = (ConnectionError, TimeoutError, ValueError, RecursionError, OverflowError)


def parse(msg):
    if msg.type != WSMsgType.TEXT:
        raise ValueError("Expected text")
    obj = json.loads(msg.data)
    if not isinstance(obj, dict):
        raise ValueError("Expected object")
    json.dumps(obj, allow_nan=False, ensure_ascii=False).encode()
    return obj


def matches(value, secret):
    return isinstance(value, str) and value.isascii() and secrets.compare_digest(value, secret)


async def send(ws, obj):
    async with asyncio.timeout(1):
        await ws.send_json(obj, dumps=lambda x: json.dumps(x, ensure_ascii=False, allow_nan=False))


@dataclass
class Link:
    web: web.WebSocketResponse
    device: web.WebSocketResponse
    session: str = field(default_factory=lambda: secrets.token_hex(16))
    last_id: int = 0
    pending: set = field(default_factory=set)

    def request(self, obj):
        seq = obj.get("id")
        if (set(obj) != {"type", "id", "op", "token", "body"} or obj["type"] != "rpc"
                or type(seq) is not int or not self.last_id < seq < 2**53
                or not isinstance(obj["op"], str) or obj["op"] not in OPERATIONS
                or not isinstance(obj["token"], str) or len(obj["token"]) > 128
                or len(self.pending) >= 16):
            raise ValueError("Invalid request or too many outstanding operations")
        self.last_id = seq
        self.pending.add(seq)
        return dict(obj, session=self.session)


class Relay:
    def __init__(self, device_key, operator_key):
        if matches(device_key, operator_key):
            raise ValueError("Device and operator must have different credentials")
        self.device_key = device_key
        self.operator_key = operator_key
        self.device = self.link = None

    async def robot(self, request):
        auth = request.headers.getall("Authorization", [])
        if "Origin" in request.headers or len(auth) != 1 or not matches(auth[0], "Bearer " + self.device_key):
            raise web.HTTPForbidden()
        if self.device is not None:
            raise web.HTTPConflict()
        ws = web.WebSocketResponse(heartbeat=3, timeout=1, compress=False, max_msg_size=4 * 1024**2)
        await ws.prepare(request)
        try:
            async with asyncio.timeout(4):
                ready = parse(await ws.receive())
            if ready != {"type": "ready", "mode": "MOCK"} or self.device is not None:
                raise ValueError("Unexpected robot")
            self.device = ws
            async for msg in ws:
                reply = parse(msg)
                link = self.link
                # Ignore late replies from a previous operator, even when ids coincide.
                if not link or link.device is not ws or reply.pop("session", None) != link.session:
                    continue
                seq = reply.get("id")
                if reply.get("type") != "reply" or type(seq) is not int or seq not in link.pending:
                    raise ValueError("Unmatched reply")
                link.pending.remove(seq)
                try:
                    await send(link.web, reply)
                except NETWORK_ERRORS:
                    await link.web.close()
        except NETWORK_ERRORS:
            pass
        finally:
            if self.device is ws:
                self.device = None
                if self.link and self.link.device is ws:
                    await self.link.web.close(code=1011, message=b"Robot disconnected")
            await ws.close()
        return ws

    async def operator(self, request):
        ws = web.WebSocketResponse(heartbeat=3, timeout=1, compress=False, max_msg_size=131072)
        await ws.prepare(request)
        link = None
        try:
            async with asyncio.timeout(5):
                login = parse(await ws.receive())
            if set(login) != {"type", "key"} or login["type"] != "login" or not matches(login["key"], self.operator_key):
                await send(ws, {"type": "error", "error": "운영자 인증에 실패했습니다."})
            elif self.device is None:
                await send(ws, {"type": "error", "error": "로봇이 연결되지 않았습니다."})
            elif self.link is not None:
                await send(ws, {"type": "error", "error": "다른 관제 화면이 연결되어 있습니다."})
            else:
                self.link = link = Link(ws, self.device)
                await send(link.device, {"type": "open", "session": link.session})
                await send(ws, {"type": "ready", "mode": "MOCK"})
                # Only the operator can originate a gateway heartbeat. WS ping
                # frames test transport health and cannot extend a motion lease.
                async with asyncio.timeout(8 * 3600):
                    async for msg in ws:
                        await send(link.device, link.request(parse(msg)))
        except NETWORK_ERRORS:
            pass
        finally:
            if link is not None and self.link is link:
                self.link = None
                try:
                    await send(link.device, {"type": "close", "session": link.session})
                except NETWORK_ERRORS:
                    await link.device.close()
            await ws.close()
        return ws

    async def shutdown(self, app):
        for ws in (self.link and self.link.web, self.device):
            if ws is not None:
                with suppress(ConnectionError):
                    await ws.close(code=1001, message=b"Relay shutdown")


def build_app(origin, device_key, operator_key):
    url = urlsplit(origin)
    if (not re.fullmatch(r"https://[a-z0-9.-]+(?::[0-9]{1,5})?", origin)
            or not url.hostname or url.port in (0, 443)):
        raise ValueError("Expected the exact browser origin, e.g. https://localhost:9443 or https://host")
    relay = Relay(device_key, operator_key)

    @web.middleware
    async def guard(request, handler):
        check_origin = "Origin" in request.headers or request.path == "/v1/operator"
        if (not request.secure or request.headers.getall("Host", []) != [url.netloc]
                or request.query_string or request.method != "GET"
                or (check_origin and request.headers.getall("Origin", []) != [origin])):
            raise web.HTTPForbidden()
        return await handler(request)

    app = web.Application(middlewares=[guard])
    app.on_shutdown.append(relay.shutdown)
    app.router.add_get("/v1/robot", relay.robot)
    app.router.add_get("/v1/operator", relay.operator)
    headers = {
        "Cache-Control": "no-store", "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer",
        "Content-Security-Policy": "default-src 'self'; img-src 'self' data:; "
                                   f"connect-src 'self' wss://{url.netloc}; frame-ancestors 'none'; "
                                   "object-src 'none'; base-uri 'none'; form-action 'none'",
    }
    assets = {}
    for path in ("index.html", "app.js", "map.js", "scene.js", "style.css", "cloud.js", "cloud.css"):
        folder = HERE / "static" if path.startswith("cloud.") else WEB
        data = (folder / path).read_text(encoding="utf-8")
        mime = {".js": "text/javascript", ".css": "text/css", ".html": "text/html"}[Path(path).suffix]
        if path == "index.html":
            tag = '<script type="module" src="/app.js"></script>'
            if data.count(tag) != 1:
                raise ValueError("Cannot locate console entry point")
            data = data.replace(tag, '<link rel="stylesheet" href="/cloud.css" />\n    '
                                '<script type="module" src="/cloud.js"></script>')
            path = ""
        assets["/" + path] = (data, mime)

    async def asset(request):
        data, mime = assets[request.path]
        return web.Response(text=data, content_type=mime, headers=headers)

    for path in assets:
        app.router.add_get(path, asset)
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9443)
    parser.add_argument("--origin", required=True)
    for arg in ("cert", "key", "device-key-file", "operator-key-file"):
        parser.add_argument("--" + arg, type=Path, required=True)
    args = parser.parse_args()
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.minimum_version = ssl.TLSVersion.TLSv1_2
    tls.load_cert_chain(args.cert, args.key)
    app = build_app(args.origin, read_key(args.device_key_file), read_key(args.operator_key_file))
    web.run_app(app, host=args.host, port=args.port, ssl_context=tls, access_log=None, shutdown_timeout=2)


if __name__ == "__main__":
    main()
