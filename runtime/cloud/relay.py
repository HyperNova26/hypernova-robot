# SPDX-License-Identifier: Apache-2.0
"""Authenticated TLS rendezvous for one simulation. No ROS or motion authority."""
import argparse
import asyncio
from contextlib import suppress
from dataclasses import dataclass, field
import json
from pathlib import Path
import re
import secrets
import sqlite3
import ssl

from aiohttp import web, WSMsgType

from accounts import Accounts, Identity
from archive import Archive
from common import ALLOWED, MAX_CLIP, OPERATIONS, READ, console_origin, read_key


HERE = Path(__file__).resolve().parent
WEB = HERE.parents[1] / "ros_pkgs/hn_gateway/hn_gateway/static"
NETWORK_ERRORS = (ConnectionError, TimeoutError, ValueError, RecursionError, OverflowError, sqlite3.Error)
PRIVATE = {"Cache-Control": "no-store", "X-Content-Type-Options": "nosniff", "Referrer-Policy": "no-referrer"}
RESERVED = frozenset({"stop", "revoke", "release", "key_up"})


def parse(msg):
    if msg.type != WSMsgType.TEXT:
        raise ValueError("Expected text")
    obj = json.loads(msg.data)
    if not isinstance(obj, dict):
        raise ValueError("Expected object")
    json.dumps(obj, allow_nan=False, ensure_ascii=False).encode()
    return obj


def bearer(request, secret):
    auth = request.headers.getall("Authorization", [])
    return len(auth) == 1 and auth[0].isascii() and secrets.compare_digest(auth[0], "Bearer " + secret)


async def send(ws, obj):
    async with asyncio.timeout(1):
        await ws.send_json(obj, dumps=lambda x: json.dumps(x, ensure_ascii=False, allow_nan=False))


@dataclass
class Link:
    web: web.WebSocketResponse
    device: web.WebSocketResponse | None
    user: Identity
    session: str = field(default_factory=lambda: secrets.token_hex(16))
    media_token: str = field(default_factory=lambda: secrets.token_urlsafe(32))
    last_id: int = 0
    pending: dict = field(default_factory=dict)

    def request(self, obj):
        seq = obj.get("id")
        if (set(obj) != {"type", "id", "op", "token", "body"} or obj["type"] != "rpc"
                or type(seq) is not int or not self.last_id < seq < 2**53
                or not isinstance(obj["op"], str) or obj["op"] not in OPERATIONS | {"revoke"}
                or not isinstance(obj["token"], str) or len(obj["token"]) > 128):
            raise ValueError("Invalid request")
        self.last_id = seq
        if (not self.device or obj["op"] not in ALLOWED[self.user.role]
                or (self.user.role != "operator" and obj["token"])):
            return None
        # Pending RPCs have already left the relay. Retain their IDs so even
        # a late response still matches the right login and request.
        op, body = obj["op"], obj["body"]
        if op == "command" and isinstance(body, dict) and body.get("action") == "stop":
            op = "stop"
        elif (op == "teleop" and isinstance(body, dict) and body.get("pressed") is False
              and body.get("prepare") is not True):
            op = "key_up"
        if op in RESERVED:
            if sum(item == op for item in self.pending.values()) >= 4:
                raise asyncio.QueueFull
        elif sum(item not in RESERVED for item in self.pending.values()) >= 16:
            raise asyncio.QueueFull
        self.pending[seq] = op
        return dict(obj, session=self.session)


class Relay:
    def __init__(self, device_key, directory, mode="MOCK"):
        if mode not in ("MOCK", "SIM"):
            raise ValueError("Simulation mode required")
        self.mode = mode
        self.device_key = device_key
        self.accounts = Accounts(directory / "accounts.sqlite3")
        self.archive = Archive(directory / ("clips.sqlite3" if mode == "MOCK" else "sim-clips.sqlite3"))
        self.device = None
        self.links = {}
        self.logins = asyncio.Semaphore(2)
        self.uploads = asyncio.Semaphore(1)

    def require_device(self, request):
        if "Origin" in request.headers or not bearer(request, self.device_key):
            raise web.HTTPForbidden()

    async def robot(self, request):
        self.require_device(request)
        if self.device is not None:
            raise web.HTTPConflict()
        ws = web.WebSocketResponse(heartbeat=3, timeout=1, compress=False, max_msg_size=4 * 1024**2)
        await ws.prepare(request)
        try:
            async with asyncio.timeout(4):
                ready = parse(await ws.receive())
            if ready != {"type": "ready", "mode": self.mode} or self.device is not None:
                raise ValueError("Unexpected robot")
            self.device = ws
            async for msg in ws:
                reply = parse(msg)
                link = self.links.get(reply.pop("session", None))
                if not link or link.device is not ws:
                    continue  # Late replies never cross a login boundary.
                seq = reply.get("id")
                if reply.get("type") != "reply" or type(seq) is not int or seq not in link.pending:
                    raise ValueError("Unmatched reply")
                op = link.pending.pop(seq)
                revoked = reply.pop("revoked_session", None)
                if revoked and op == "revoke" and link.user.role == "supervisor":
                    target = self.links.get(revoked)
                    if target and target.user.role == "operator":
                        # The robot already released this exact grant.
                        await target.web.close(code=4003, message=b"Control revoked")
                        await asyncio.to_thread(self.accounts.audit, link.user.username, "revoked", target.user.username)
                try:
                    await send(link.web, reply)
                except NETWORK_ERRORS:
                    await link.web.close()
        except NETWORK_ERRORS:
            pass
        finally:
            if self.device is ws:
                self.device = None
                await asyncio.gather(*(link.web.close(code=1011, message=b"Robot disconnected")
                                       for link in list(self.links.values()) if link.device is ws))
            await ws.close()
        return ws

    async def authenticate(self, ws):
        async with asyncio.timeout(5):
            login = parse(await ws.receive())
            if set(login) != {"type", "username", "password"} or login["type"] != "login":
                return None
            async with self.logins:
                return await asyncio.to_thread(self.accounts.authenticate, login["username"], login["password"])

    async def valid(self, link):
        try:
            return (await asyncio.to_thread(self.accounts.valid, link.user)
                    and not link.web.closed and link.session in self.links)
        except sqlite3.Error:
            return False

    async def monitor(self, link):
        # Changes through the local admin CLI also revoke idle sessions.
        while await self.valid(link):
            await asyncio.sleep(.25)
        await link.web.close(code=4003, message=b"Account changed")

    async def forward(self, link, obj):
        try:
            frame = link.request(obj)
        except asyncio.QueueFull:
            # Keep reading this socket so a following stop can still pass.
            await send(link.web, dict(type="reply", id=obj["id"], status=503,
                                      error="처리 대기 중인 요청이 많아 전송하지 못했습니다."))
            return
        if not frame:
            await asyncio.to_thread(self.accounts.audit, link.user.username, "denied", obj["op"])
            await send(link.web, dict(type="reply", id=obj["id"], status=403, error="요청 권한이 없습니다."))
            return
        if not await self.valid(link):
            raise ValueError("Account changed")
        await send(link.device, frame)
        if obj["op"] not in READ | {"teleop", "heartbeat"}:
            action = (obj["body"].get("action") if obj["op"] in ("command", "inject")
                      and isinstance(obj["body"], dict) else None)
            label = action if isinstance(action, str) and re.fullmatch("[a-z_]{1,32}", action) else ""
            await asyncio.to_thread(self.accounts.audit, link.user.username, "request." + obj["op"], label)

    async def operator(self, request):
        ws = web.WebSocketResponse(heartbeat=3, timeout=1, compress=False, max_msg_size=131072)
        await ws.prepare(request)
        link = watcher = None
        try:
            user = await self.authenticate(ws)
            if not user:
                await send(ws, {"type": "error", "error": "계정 인증에 실패했습니다."})
            elif len(self.links) >= 8 or (user.role == "operator" and self.device is not None and any(
                    x.user.role == "operator" and x.device is self.device for x in self.links.values())):
                await send(ws, {"type": "error", "error": "현재 접속할 수 없습니다. 기존 관제 연결을 확인하세요."})
            else:
                link = Link(ws, self.device, user)
                self.links[link.session] = link
                watcher = asyncio.create_task(self.monitor(link))
                if link.device is not None:
                    await send(link.device, dict(type="open", session=link.session, username=user.username, role=user.role))
                await send(ws, dict(type="ready", mode=self.mode, username=user.username, role=user.role,
                                    online=link.device is not None, media_token=link.media_token))
                async with asyncio.timeout(8 * 3600):
                    async for msg in ws:
                        await self.forward(link, parse(msg))
        except NETWORK_ERRORS:
            pass
        finally:
            if link:
                self.links.pop(link.session, None)
                watcher.cancel()
                if link.device is not None:
                    try:
                        await send(link.device, {"type": "close", "session": link.session})
                    except NETWORK_ERRORS:
                        await link.device.close()
                with suppress(asyncio.CancelledError, ConnectionError):
                    await watcher
            await ws.close()
        return ws

    async def upload(self, request):
        self.require_device(request)
        if (request.content_type != "video/webm" or "Content-Encoding" in request.headers
                or not request.content_length or request.content_length > MAX_CLIP):
            raise web.HTTPBadRequest()
        try:
            meta = json.loads(request.headers.get("X-HN-Clip", ""))
            if (not isinstance(meta, dict) or meta.get("id") != request.match_info["clip"]
                    or meta.get("source") != self.mode):
                raise ValueError("Clip id mismatch")
            async with self.uploads, asyncio.timeout(30):
                data = await request.read()
                await asyncio.to_thread(self.archive.save, meta, data)
        except (ValueError, RecursionError, OverflowError):
            raise web.HTTPBadRequest()
        except (FileExistsError, sqlite3.IntegrityError):
            raise web.HTTPConflict()
        except BufferError:
            return web.Response(status=507)
        return web.json_response({"id": meta["id"], "sha256": meta["sha256"]}, headers=PRIVATE)

    async def media(self, request):
        link = next((x for x in self.links.values() if bearer(request, x.media_token)), None)
        if not link or not await self.valid(link):
            raise web.HTTPForbidden()
        clip = request.match_info.get("clip")
        if not clip:
            return web.json_response({"clips": await asyncio.to_thread(self.archive.list)}, headers=PRIVATE)
        try:
            data = await asyncio.to_thread(self.archive.video, clip)
        except ValueError:
            raise web.HTTPConflict()
        if data is None:
            raise web.HTTPNotFound()
        if not await self.valid(link):
            raise web.HTTPForbidden()
        await asyncio.to_thread(self.accounts.audit, link.user.username, "clip.read", clip)
        return web.Response(body=data, content_type="video/webm", headers=PRIVATE)

    async def shutdown(self, app):
        sockets = [x.web for x in self.links.values()] + [self.device]
        await asyncio.gather(*(ws.close(code=1001, message=b"Relay shutdown") for ws in sockets if ws is not None))


def build_app(origin, device_key, directory, *, mode="MOCK", published=False):
    url = console_origin(origin)
    if mode == "SIM" and not published and url.hostname != "127.0.0.1":
        raise ValueError("SIM requires a loopback origin")
    relay = Relay(device_key, directory, mode)

    @web.middleware
    async def guard(request, handler):
        check_origin = "Origin" in request.headers or request.path == "/v1/operator"
        if (not request.secure or request.headers.getall("Host", []) != [url.netloc]
                or request.query_string or request.method not in ("GET", "PUT")
                or (check_origin and request.headers.getall("Origin", []) != [origin])):
            raise web.HTTPForbidden()
        return await handler(request)

    app = web.Application(middlewares=[guard], client_max_size=MAX_CLIP + 1)
    app.on_shutdown.append(relay.shutdown)
    app.router.add_get("/v1/robot", relay.robot)
    app.router.add_get("/v1/operator", relay.operator)
    app.router.add_get("/v1/clips", relay.media)
    app.router.add_get("/v1/clips/{clip:[0-9a-f]{32}}", relay.media)
    app.router.add_put("/v1/clips/{clip:[0-9a-f]{32}}", relay.upload)
    headers = {
        **PRIVATE,
        "Content-Security-Policy": "default-src 'self'; img-src 'self' data:; media-src 'self' blob:; "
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


def server_tls(cert, key):
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.minimum_version = ssl.TLSVersion.TLSv1_2
    tls.load_cert_chain(cert, key, password=lambda: b"")
    return tls


def serve(host, port, origin, device_key, directory, mode, tls, *, published=False):
    app = build_app(origin, device_key, directory, mode=mode, published=published)
    web.run_app(app, host=host, port=port, ssl_context=tls, access_log=None, shutdown_timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9443)
    parser.add_argument("--origin", required=True)
    parser.add_argument("--mode", choices=("MOCK", "SIM"), default="MOCK")
    for arg in ("cert", "key", "device-key-file", "data-dir"):
        parser.add_argument("--" + arg, type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "SIM" and (args.host != "127.0.0.1" or args.origin != f"https://127.0.0.1:{args.port}"):
        parser.error("SIM requires the matching 127.0.0.1 origin and listener")
    serve(args.host, args.port, args.origin, read_key(args.device_key_file), args.data_dir,
          args.mode, server_tls(args.cert, args.key))


if __name__ == "__main__":
    main()
