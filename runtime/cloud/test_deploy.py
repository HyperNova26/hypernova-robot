# SPDX-License-Identifier: Apache-2.0
"""Configuration, offline validation and an isolated published SIM link on Linux loopback."""
import asyncio
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import unittest

import deploy
from test_link import CloudFixture, HERE, aiohttp, credentials
from relay import build_app
from test_sim_link import stationary_gateway


PROFILES = HERE / "profiles"


class Profiles(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.config = self.root / "profile.toml"
        self.text = (PROFILES / "seraph.toml").read_text()

    def test_shipped_profiles_use_same_contract_and_different_public_routes(self):
        cloud = deploy.load(PROFILES / "cloud.toml")
        school = deploy.load(PROFILES / "seraph.toml")
        self.assertEqual(cloud.robot_url, "wss://patrol.example.org/v1/robot")
        self.assertEqual(school.robot_url, "wss://patrol-seraph.example.org:18443/v1/robot")
        self.assertEqual((cloud.mode, cloud.robot.sim_port), (school.mode, school.robot.sim_port))
        self.assertNotEqual(cloud.relay.bind, school.relay.bind)
        self.assertIsNone(cloud.robot.ca_file)
        self.assertEqual(school.robot.ca_file, PROFILES / "secrets/ca.pem")
        self.assertNotEqual(cloud.robot.data_dir, school.robot.data_dir)
        with self.assertRaisesRegex(ValueError, "loopback"):
            build_app(school.origin, "unused", self.root, mode="SIM")

    def test_invalid_contract_rejected_before_files_or_network(self):
        for old, new in [('version = 1', 'version = true'), ('"SIM"', '"REAL"'),
                         ('"SIM"', '"MOCK"'), ('"published"', '"public"'),
                         ('"published"', '"loopback"'), ('port = 9443', 'port = true'),
                         ('port = 9443', 'port = 65536'), ('sim_port = 18080', 'sim_port = 80'),
                         ('"127.0.0.1"', '"*:9443"'), ('"secrets/tls.key"', '""'),
                         ('sim_port = 18080', 'gateway_host = "remote"'),
                         ('ca_file = "secrets/ca.pem"', 'verify_tls = false'),
                         ('key_file = "secrets/tls.key"', 'private_key = "inline"')]:
            with self.subTest(setting=old, value=new), self.assertRaises(ValueError):
                self.config.write_text(self.text.replace(old, new))
                deploy.load(self.config)
        for origin in ("http://example.org", "wss://example.org", "https://example.org:443",
                       "https://example.org/", "https://example.org:065", "https://example.org:65536",
                       "https://example.org?x", "https://host/#x", "https://user@host", "https://host:0",
                       "https://0.0.0.0", "https://127.1", "https://bad..host", "https://*.example.org"):
            with self.subTest(origin=origin), self.assertRaises(ValueError):
                self.config.write_text(self.text.replace("https://patrol-seraph.example.org:18443", origin))
                deploy.load(self.config)

    def test_loopback_cannot_publish_by_mistake(self):
        content = self.text.replace('"published"', '"loopback"').replace("patrol-seraph.example.org:18443",
                                                                         "127.0.0.1:9443")
        self.config.write_text(content)
        self.assertEqual(deploy.load(self.config).network, "loopback")
        for old, new in [('bind = "127.0.0.1"', 'bind = "0.0.0.0"'), (":9443", ":9444"),
                         ("18080", "9443")]:
            with self.subTest(value=new), self.assertRaises(ValueError):
                self.config.write_text(content.replace(old, new))
                deploy.load(self.config)

    def test_check_reads_only_local_role_files_and_writes_nothing(self):
        credentials(self.root)
        self.config.write_text(self.text.replace("secrets/fullchain.pem", "tls.pem")
                               .replace("secrets/tls.key", "tls.key").replace("secrets/device", "device"))
        # No robot CA installed on the relay. No relay private key on the robot.
        base = [sys.executable, "-B", HERE / "deploy.py", "--config", self.config, "--check"]
        for role in ("relay", "robot"):
            if role == "robot":
                (self.root / "tls.key").unlink()
                self.config.write_text(self.config.read_text().replace("secrets/ca.pem", "tls.pem"))
            result = subprocess.run([*base, role], capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("offline", result.stdout)
            self.assertNotIn((self.root / "device").read_text(), result.stdout + result.stderr)
            self.assertFalse((self.root / "state").exists())
        (self.root / "device").chmod(0o644)
        with self.assertRaisesRegex(ValueError, "private"):
            deploy.start(deploy.load(self.config), "robot", check=True)


class PublishedSim(CloudFixture):
    mode = "SIM"

    async def asyncSetUp(self):
        # Model two hosts on separate loopback addresses. Only the authenticated
        # relay is published. No real device, nonlocal listener, DNS or external CA.
        port = stationary_gateway(self)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        config = self.root / "seraph.toml"
        with socket.socket() as sock:
            sock.bind(("127.0.0.2", 0))
            listen = sock.getsockname()[1]
        self.origin = f"https://127.0.0.2:{listen}"
        self.base = f"wss://127.0.0.2:{listen}/v1/"
        config.write_text((PROFILES / config.name).read_text()
                          .replace("https://patrol-seraph.example.org:18443", self.origin)
                          .replace('bind = "127.0.0.1"', 'bind = "127.0.0.2"')
                          .replace("port = 9443", f"port = {listen}")
                          .replace("sim_port = 18080", f"sim_port = {port}"))
        profile = deploy.load(config)
        secrets = self.root / "secrets"
        secrets.mkdir()
        _, _, _, operator = await asyncio.to_thread(credentials, secrets)
        profile.relay.data_dir.parent.mkdir(parents=True)
        (secrets / "server").rename(profile.relay.data_dir)
        self.key, self.token = operator.read_text(), ""
        subprocess.run(["openssl", "req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256",
                        "-nodes", "-days", "1", "-subj", "/CN=127.0.0.2", "-addext", "subjectAltName=IP:127.0.0.2",
                        "-keyout", profile.relay.key_file, "-out", profile.relay.cert_file],
                       check=True, capture_output=True, timeout=5)
        profile.robot.ca_file.write_bytes(profile.relay.cert_file.read_bytes())
        tls = ssl.create_default_context(cafile=profile.robot.ca_file)
        self.http = aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=tls))
        self.addAsyncCleanup(self.http.close)
        args = ("deploy.py", "--config", config)
        self.relay_args = (*args, "relay")
        await self.start_relay()
        self.robot = await self.launch(*args, "robot")
        await self.connect()

    async def test_sim_gateway_stays_local_and_relay_requires_its_own_trust_root(self):
        state = await self.claim()
        self.assertEqual(state["nav2"]["physics"]["feedback_axes"], 12)
        self.assertNotEqual(self.local.token, self.token)
        with self.assertRaises(aiohttp.ClientConnectorCertificateError):
            async with self.http.get(self.origin, ssl=ssl.create_default_context(cafile=self.root / "secrets/tls.pem")):
                self.fail("untrusted relay")
        await self.rpc("release", {})
        self.assertIsNone(self.local.token)
