# SPDX-License-Identifier: Apache-2.0
"""Opt-in loopback mTLS front end to a single, otherwise unexposed MOCK/SIM Gateway."""
import hashlib
from pathlib import Path
import secrets
import ssl

from .gateway import Gateway
from .server import POST, Server


def _roster(entries):
    """Bind each accepted leaf certificate to one role and one display name."""
    roster = {}
    names = set()
    for path, name, role in entries:
        der = ssl.PEM_cert_to_DER_cert(Path(path).read_text(encoding="ascii"))
        pin = hashlib.sha256(der).digest()
        if (pin in roster or not isinstance(name, str) or not 1 <= len(name) <= 32
                or name != name.strip() or not name.isprintable() or name in names
                or role not in ("operator", "observer", "supervisor")):
            raise ValueError("Invalid or ambiguous console identity")
        roster[pin] = name, role
        names.add(name)
    if not {"operator", "supervisor"} <= {role for _, role in roster.values()}:
        raise ValueError("Separate operator and supervisor credentials required")
    return roster


class _Control:
    """Only the gateway event loop can change ownership, issue tickets or revoke a grant."""

    def __init__(self, gateway, roster):
        if not isinstance(gateway, Gateway) or gateway.mode not in ("MOCK", "SIM") or gateway.token:
            raise ValueError("Expected an unclaimed MOCK or SIM gateway")
        self.app = gateway
        self.mode, self.period, self.speed = gateway.mode, gateway.period, gateway.speed
        self.roster = roster
        self.disabled = frozenset()
        self.owner = self.grant = None

    def authorize(self, pin, op=None):
        if pin not in self.roster or pin in self.disabled:
            raise PermissionError("등록된 운영 단말 인증서가 필요합니다.")
        name, role = self.roster[pin]
        if op in POST or op == "revoke":
            if role != ("supervisor" if op == "revoke" else "operator"):
                raise PermissionError("요청에 필요한 권한이 없습니다.")
        return name, role

    def tick(self, dt):
        self.app.tick(dt)

    def handle(self, op, session, body):
        pin, token = session
        # A higher priority withdrawal may have overtaken a queued request.
        name, role = self.authorize(pin, op)
        app = self.app
        app._expire(app.clock())
        if op == "state" and not app._owns(token):
            # The UI clears its expired session on a read-only snapshot.
            token = ""
        if token and (pin != self.owner or not app._owns(token)):
            raise PermissionError("인증서와 현재 조종 세션이 일치하지 않습니다.")
        if op == "revoke":
            # A delayed supervisor action must never end a subsequent lease.
            if not app.token or not self.grant or body != {"grant": self.grant}:
                raise ValueError("조종권 상태를 다시 확인하세요.")
            self.disabled = self.disabled.union((self.owner,))
            self.owner = self.grant = None
            app._disconnect()
            return {"revoked": True}
        if op == "claim":
            if not isinstance(body, dict):
                raise ValueError("JSON 객체가 필요합니다.")
            # Identity is always supplied by the certificate roster.
            body = {"operator": name}
        result = app.handle(op, token, body)
        if op == "claim":
            self.owner, self.grant = pin, secrets.token_hex(16)
        elif op == "state" and role == "supervisor":
            result["session"]["grant"] = self.grant if app.token else None
        return result


class SecureServer(Server):
    """One localhost HTTPS listener, with no cleartext listener or fallback.

    'roster' takes (client leaf PEM path, operator name, role) entries.
    Revocation disables the certificate until shutdown. Remove it from the
    deployment roster before restarting to withdraw that credential durably.
    """

    scheme = "https"
    post_actions = POST | {"revoke"}

    def __init__(self, gateway, campus, port, synthetic, *, certificate, key, client_ca, roster):
        control = _Control(gateway, _roster(roster))
        context = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        context.minimum_version = ssl.TLSVersion.TLSv1_3
        context.verify_mode = ssl.CERT_REQUIRED
        context.num_tickets = 0
        context.load_cert_chain(certificate, key)
        context.load_verify_locations(cafile=client_ca)
        self.context = context
        super().__init__(control, campus, port, synthetic)

    def finish_request(self, request, client_address):
        # Handshake in the worker so an idle client cannot block accept or ticks.
        request.settimeout(3.)
        try:
            with self.context.wrap_socket(request, server_side=True) as connection:
                super().finish_request(connection, client_address)
                # A rejected POST may still have an unread body. Finish the
                # TLS exchange before closing TCP so the client sees the 403.
                connection.settimeout(.2)
                connection.unwrap().close()
        except (ssl.SSLError, ConnectionError, TimeoutError):
            return

    def credentials(self, connection, token):
        pin = hashlib.sha256(connection.getpeercert(binary_form=True)).digest()
        self.gateway.authorize(pin)  # Includes static assets and the map.
        return pin, token

    def call(self, op, token, body):
        self.gateway.authorize(token[0], op)
        return super().call(op, token, body)

    def run(self, stopped):
        try:
            super().run(stopped)
        finally:
            self.gateway.app._disconnect()
