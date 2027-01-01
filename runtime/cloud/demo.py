# SPDX-License-Identifier: Apache-2.0
"""Run an isolated TLS relay and a MOCK or local integrated SIM adapter on loopback."""
import argparse
import asyncio
from pathlib import Path
import secrets
import ssl
import subprocess
import sys
from tempfile import TemporaryDirectory

from aiohttp import web

from accounts import Accounts, ROLES
from common import read_key
from relay import build_app, HERE


def credentials(root):
    tls, cert = root / "tls.key", root / "tls.pem"
    device, operator = root / "device", root / "operator"
    accounts = Accounts(root / "server" / "accounts.sqlite3")
    for path in (device, *(root / role for role in ROLES)):
        path.write_text(secrets.token_hex(32))
        path.chmod(0o600)
        if path != device:
            accounts.add(path.name, path.name, path.read_text())
    subprocess.run(
        ["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256",
         "-nodes", "-days", "1", "-subj", "/CN=127.0.0.1", "-addext", "subjectAltName=IP:127.0.0.1",
         "-keyout", tls, "-out", cert], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    return tls, cert, device, operator


async def serve(root, port, sim_port=None):
    mode = "SIM" if sim_port is not None else "MOCK"
    key, cert, device, _ = credentials(root)
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    tls.load_cert_chain(cert, key)
    origin = f"https://127.0.0.1:{port}"
    app = build_app(origin, read_key(device), root / "server", mode=mode)
    runner = web.AppRunner(app, access_log=None, shutdown_timeout=2)
    await runner.setup()
    try:
        await web.TCPSite(runner, "127.0.0.1", port, ssl_context=tls).start()
        child = await asyncio.create_subprocess_exec(
            sys.executable, "-B", HERE / "robot.py", "--url", f"wss://127.0.0.1:{port}/v1/robot",
            "--ca", cert, "--device-key-file", device, "--data-dir", root / mode.lower(),
            *(("--sim-port", str(sim_port)) if sim_port is not None else ()))
        try:
            print(f"HYPER {mode} · {origin}\n임시 계정과 비밀번호 파일 · operator, observer, supervisor · {root}\n임시 인증서 · {cert}", flush=True)
            raise SystemExit(await child.wait())
        finally:
            if child.returncode is None:
                child.terminate()
                await child.wait()
    finally:
        await runner.cleanup()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=9443)
    parser.add_argument("--sim-port", type=int, help="Attach to an existing loopback M36/M42 SIM")
    args = parser.parse_args()
    if not 1024 <= args.port <= 65535:
        parser.error("expected an unprivileged port between 1024 and 65535")
    if args.sim_port is not None and (not 1024 <= args.sim_port <= 65535 or args.sim_port == args.port):
        parser.error("use a distinct unprivileged SIM port")
    with TemporaryDirectory(prefix="hn-demo-") as directory:
        try:
            asyncio.run(serve(Path(directory), args.port, args.sim_port))
        except KeyboardInterrupt:
            pass
