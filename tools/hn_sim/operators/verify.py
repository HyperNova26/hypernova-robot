#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M34 protected console acceptance on localhost and an isolated, persistent MOCK patrol."""
import argparse
from contextlib import contextmanager
import hashlib
from http.client import HTTPConnection, HTTPSConnection, RemoteDisconnected
import json
from pathlib import Path
import ssl
import subprocess
import sys
import tempfile
import threading
import time

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT/"ros_pkgs"/pkg) for pkg in ("hn_gateway", "hn_patrol")]

from hn_gateway.gateway import Gateway, LEASE
from hn_gateway.secure_server import SecureServer
from hn_patrol.engine import Patrol
from hn_patrol.route import CampusMap
from hn_patrol.sim import Simulator


def certificates(folder):
    """The private test CA and leaf keys never leave the temporary directory."""
    def openssl(*args):
        subprocess.run(["openssl", *args], cwd=folder, check=True, stdout=subprocess.DEVNULL,
                       stderr=subprocess.PIPE)

    def key(name):
        return ["-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:prime256v1", "-nodes",
                "-keyout", name+".key", "-subj", "/CN="+name]

    openssl("req", "-x509", *key("ca"), "-days", "1", "-addext", "basicConstraints=critical,CA:TRUE",
            "-out", "ca.pem")
    for name in ("service", "operator1", "operator2", "observer", "supervisor", "unlisted"):
        purpose = ("serverAuth\nsubjectAltName=IP:127.0.0.1" if name == "service" else "clientAuth")
        (folder/"ext").write_text("basicConstraints=critical,CA:FALSE\nextendedKeyUsage="+purpose+"\n")
        openssl("req", "-new", *key(name), "-out", "leaf.csr")
        openssl("x509", "-req", "-in", "leaf.csr", "-days", "1", "-CA", "ca.pem", "-CAkey", "ca.key",
                "-CAcreateserial", "-extfile", "ext", "-out", name+".pem")


@contextmanager
def serve(folder, restart=False):
    campus = CampusMap.synthetic()
    patrol = Patrol(folder/"patrol.sqlite", campus)
    try:
        sim = Simulator(patrol)
        if not restart:
            sim.seed_demo()
        entries = [(folder/(n+".pem"), n, "operator" if n.startswith("operator") else n)
                   for n in ("operator1", "operator2", "supervisor", "observer")
                   if not restart or n != "operator1"]
        gateway = Gateway(patrol, sim)
        config = dict(certificate=folder/"service.pem", key=folder/"service.key", client_ca=folder/"ca.pem")
        if not restart:
            for bad in ([], entries+[entries[0]], entries[:2], [(*entries[0][:2], "admin")]+entries[1:]):
                try:
                    SecureServer(gateway, campus, 0, True, **config, roster=bad).server_close()
                except ValueError:
                    continue
                raise AssertionError("accepted ambiguous roster")
        server = SecureServer(gateway, campus, 0, True, **config, roster=entries)
        assert server.server_address[0] == "127.0.0.1"
        stop = threading.Event()
        errors = []

        def run():
            try:
                server.run(stop)
            except BaseException as exc:
                errors.append(exc)

        thread = threading.Thread(target=run, daemon=True)
        thread.start()
        try:
            yield server.server_port
        finally:
            stop.set()
            thread.join(5)
            if errors:
                raise errors[0]
            assert not thread.is_alive()
    finally:
        patrol.close()


class Client:
    def __init__(self, folder, port, name, *, plain=False):
        self.port, self.plain, self.token = port, plain, ""
        self.context = ssl.create_default_context(cafile=folder/"ca.pem")
        if name:
            self.context.load_cert_chain(folder/(name+".pem"), folder/(name+".key"))

    def call(self, op, data=None, *, token=None, expect=200, scheme="https"):
        conn = (HTTPConnection("127.0.0.1", self.port, timeout=3) if self.plain else
                HTTPSConnection("127.0.0.1", self.port, timeout=3, context=self.context))
        try:
            conn.connect()
            if not self.plain:
                self.version = conn.sock.version()
            headers = {"Origin": f"{scheme}://127.0.0.1:{self.port}", "Content-Type": "application/json",
                       "X-HN-Session": self.token if token is None else token}
            conn.request("GET" if data is None else "POST", "/api/"+op,
                         None if data is None else json.dumps(data), headers)
            response = conn.getresponse()
            result = json.loads(response.read())
            assert response.status == expect, (op, expect, response.status, result.get("error"))
            return result
        finally:
            conn.close()

    def claim(self):
        self.token = self.call("claim", {"operator": "spoofed name"}, token="")["token"]
        return self.call("state")

    def wait(self, predicate, timeout=3.):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            s = self.call("state")
            if predicate(s):
                return s
            time.sleep(.02)
        raise AssertionError(("console timeout", s["phase"], s["reason"]))


def command(state, action, key, **params):
    if action != "enqueue":
        params.update(run_id=state["run_id"])
    params.update(expected_queue_version=state["queue_version"])
    return dict(request_id=key, action=action, params=params, ticket=state["session"]["ticket"])


def trial(folder):
    checks, trace = {}, []

    def check(label, ok=True):
        assert ok and label not in checks, label
        checks[label] = True

    def observe(label, s):
        trace.append(dict(case=label, run_id=s["run_id"], attempt=s["attempt"], phase=s["phase"],
                          queue=s["queue_state"], reason=s["reason"], owner=s["session"]["owner"],
                          command=s["robot"]["command"], stopped=s["robot"]["stopped"]))

    def held(s):
        return s["phase"] == s["queue_state"] == "HELD" and not any(s["robot"]["command"])

    def wait_held_stop(client, run_id):
        # MOCK publishes the post-step robot state. Patrol consumes that
        # observation at the next tick, not on another poll of the same tick.
        stopped_at = None

        def confirmed(s):
            nonlocal stopped_at
            assert held(s) and s["run_id"] == run_id and s["session"]["mine"]
            if stopped_at is None:
                if s["robot"]["stopped"]:
                    stopped_at = s["now"]
                return False
            assert s["robot"]["stopped"]
            return s["now"] > stopped_at

        return client.wait(confirmed)

    certificates(folder)
    with serve(folder) as port:
        alice, bob, admin, reader = (Client(folder, port, n) for n in ("operator1", "operator2", "supervisor", "observer"))
        check("reject_invalid_rosters")
        for key, peer in (("plaintext_denied", Client(folder, port, None, plain=True)),
                          ("client_certificate_required", Client(folder, port, None))):
            try:
                peer.call("map")
            except (ssl.SSLError, ConnectionResetError, BrokenPipeError, RemoteDisconnected):
                check(key)
            else:
                raise AssertionError(key)
        Client(folder, port, "unlisted").call("map", expect=403)
        check("unlisted_ca_signed_certificate_denied")
        check("tls13_verified_service", reader.call("map")["mode"] == "MOCK" and reader.version == "TLSv1.3")
        alice.call("claim", {}, scheme="http", expect=403)
        check("origin_downgrade_denied")
        reader.call("claim", {}, expect=403)
        admin.call("claim", {}, expect=403)
        check("read_and_revoke_roles_cannot_drive")
        s = alice.claim()
        first_ticket = s["session"]["ticket"]
        check("authenticated_identity", s["session"]["owner"] == "operator1" and s["session"]["mine"])
        bob.call("claim", {}, expect=400)
        bob.call("state", token=alice.token, expect=403)
        bob.call("heartbeat", dict(seq=1, ticket=first_ticket), token=alice.token, expect=403)
        check("exclusive_lease_and_certificate_binding")
        alice.call("command", command(s, "enqueue", "m34-add-job", route_id=1))
        s = alice.call("state")
        arm = command(s, "arm", "m34-enable-auto")
        alice.call("command", arm)
        moving = alice.wait(lambda s: s["run_id"] and any(s["robot"]["command"]))
        observe("authorized_auto", moving)
        run_id = moving["run_id"]
        grant = admin.call("state")["session"]["grant"]
        assert grant and grant != alice.token and "grant" not in moving["session"]
        alice.call("revoke", {"grant": grant}, expect=403)
        admin.call("revoke", {"grant": "old"}, expect=400)
        check("revoke_requires_current_grant_and_supervisor")
        admin.call("revoke", {"grant": grant})
        s = reader.call("state")
        observe("supervisor_revoke", s)
        check("revoke_stops_patrol", held(s) and s["reason"] == "DISCONNECTED" and not s["session"]["owner"])
        alice.call("command", arm, expect=403)
        alice.call("claim", {}, token="", expect=403)
        check("revoked_operator_cannot_reclaim")
        s = bob.claim()
        check("replacement_stays_held", held(s) and s["run_id"] == run_id)
        admin.call("revoke", {"grant": grant}, expect=400)
        bob.call("command", dict(command(s, "resume", "m34-stale-view"), ticket=first_ticket), expect=400)
        check("old_grant_and_ticket_denied", held(bob.call("state")))
        s = wait_held_stop(bob, run_id)
        resume = command(s, "resume", "m34-resume-1")
        receipt = bob.call("command", resume)
        assert receipt["ok"] and bob.call("command", resume) == receipt
        s = bob.wait(lambda s: any(s["robot"]["command"]))
        observe("explicit_resume", s)
        check("fresh_approval_required", s["run_id"] == run_id and s["attempt"] == 2)
        expired = bob.token
        s = reader.wait(lambda s: not s["session"]["owner"], timeout=LEASE+2)
        observe("heartbeat_loss", s)
        check("no_heartbeat_no_motion", held(s) and s["reason"] == "DISCONNECTED")
        bob.call("heartbeat", dict(seq=7, ticket=resume["ticket"]), expect=403)
        bob.call("command", resume, expect=403)
        stale = bob.call("state")["session"]
        check("expired_view_is_read_only", not stale["mine"] and not stale["ticket"])
        s = bob.claim()
        check("old_token_retired", held(s) and bob.token != expired)
        # A new lease cannot inherit the expired lease's successful movement reply.
        rejected = bob.call("command", resume, expect=400)
        after = bob.call("state")
        check("delayed_retry_cannot_resume", rejected["error"] == "REQUEST_SESSION_CHANGED"
              and held(after) and after["attempt"] == 2 and after["run_id"] == run_id)
        s = wait_held_stop(bob, run_id)
        bob.call("teleop", dict(seq=1, ticket=s["session"]["ticket"], pressed=False))
        manual = dict(seq=2, ticket=bob.call("state")["session"]["ticket"],
                      pressed=True, keys="KeyW", vx=.45, vy=0., wz=0.)
        bob.call("teleop", manual)
        s = bob.wait(lambda s: s["robot"]["vx"] > 0)
        observe("authorized_manual", s)
        previous = bob.token
    # Same SQLite store. Remove the revoked client from the next boot's roster.
    with serve(folder, restart=True) as port:
        reader, bob = (Client(folder, port, n) for n in ("observer", "operator2"))
        s = reader.call("state")
        observe("service_restart", s)
        check("restart_locked", held(s) and not s["session"]["owner"] and s["reason"] == "RESTART"
              and s["run_id"] == run_id)
        Client(folder, port, "operator1").call("claim", {}, expect=403)
        check("updated_roster_excludes_old_client")
        bob.call("teleop", manual, token=previous, expect=403)
        s = bob.claim()
        bob.call("teleop", manual, expect=400)
        s = bob.call("state")
        observe("fresh_claim", s)
        check("restart_old_input_denied", bob.token != previous and held(s))
        bob.call("release", {})
        bob.call("command", resume, expect=403)
        check("released_session_denied", held(reader.call("state")))
        report = reader.call("report/"+run_id)
        check("history_preserved", report["run"]["status"] == "HELD" and report["run"]["attempt"] == 2
              and sum(e["kind"] == "REACTIVATED" for e in report["events"]) == 1)
    return dict(passed=True, simulation_only=True, hardware_approved=False, mode="MOCK", robot_count=1,
                checks=checks, runs=[report], trace=trace, lease_s=LEASE, external_access=False,
                tls=dict(version=reader.version, mutual=True, listener="127.0.0.1", openssl=ssl.OPENSSL_VERSION))


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    with tempfile.TemporaryDirectory(prefix="hn-m34-ops-") as path:
        result = trial(Path(path))
    sources = {Path(__file__).resolve()}
    for name, module in sys.modules.items():
        if name.startswith(("hn_patrol.", "hn_gateway.")) and hasattr(module, "__file__"):
            sources.add(Path(module.__file__).resolve())
    result["sources"] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(sources)}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    print("PASS M34 mTLS MOCK", len(result["checks"]), "checks", result["runs"][0]["run"]["id"])


if __name__ == "__main__":
    main()
