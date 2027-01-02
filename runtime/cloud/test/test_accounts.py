# SPDX-License-Identifier: Apache-2.0
"""Offline account administration and session invalidation tests."""
import json
from pathlib import Path
import secrets
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import accounts
from accounts import Accounts, BACKOFF, FAILURES, Identity


class AccountTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "accounts.sqlite3"
        self.db = Accounts(self.path)
        self.name = "김관제-01"
        self.password = secrets.token_hex(20)
        self.db.add(self.name, "operator", self.password)

    def test_credentials_and_history_are_separate(self):
        self.db.add("다른계정", "observer", self.password)
        self.assertEqual(self.path.stat().st_mode & 0o777, 0o600)
        db = sqlite3.connect(self.path)
        self.addCleanup(db.close)
        hashes = db.execute("SELECT salt,digest FROM users").fetchall()
        self.assertNotEqual(hashes[0][0], hashes[1][0])
        self.assertNotEqual(hashes[0][1], hashes[1][1])
        self.assertIsNone(self.db.authenticate(self.name, "wrong"))
        self.assertIsNone(self.db.authenticate("unknown", self.password))
        self.db.audit(self.name, "claim", "MOCK")
        self.assertEqual(self.db.history(1)[0]["action"], "claim")
        self.assertNotIn(self.password.encode(), self.path.read_bytes())
        self.assertNotIn("digest", self.db.list()[0])
        self.assertNotIn("salt", self.db.list()[0])

    def test_persistent_backoff_and_recovery(self):
        with patch.object(accounts.time, "time", return_value=100):
            for attempt in range(FAILURES):
                self.assertIsNone(self.db.authenticate(self.name, None if attempt == 0 else "wrong"))
        fresh = Accounts(self.path)
        with patch.object(accounts.time, "time", return_value=100 + BACKOFF - 1):
            self.assertIsNone(fresh.authenticate(self.name, self.password))
        self.assertEqual(fresh.history(1)[0]["action"], "login.blocked")
        with patch.object(accounts.time, "time", return_value=100 + BACKOFF):
            self.assertTrue(fresh.valid(fresh.authenticate(self.name, self.password)))
        self.assertEqual(fresh.list()[0]["retry_at"], 0)

    def test_role_disable_and_password_changes_retire_live_sessions(self):
        first = self.db.authenticate(self.name, self.password)
        self.assertEqual(first, Identity(self.name, "operator", 1))
        self.assertFalse(self.db.valid(Identity(self.name, "supervisor", first.revision)))
        admin = Accounts(self.path)
        admin.set_role(self.name, "observer")
        self.assertFalse(self.db.valid(first))
        second = self.db.authenticate(self.name, self.password)
        self.assertEqual(second.role, "observer")
        admin.set_enabled(self.name, False)
        self.assertFalse(self.db.valid(second))
        self.assertIsNone(self.db.authenticate(self.name, self.password))
        admin.set_enabled(self.name, True)
        self.assertFalse(self.db.valid(second))
        third = self.db.authenticate(self.name, self.password)
        replacement = secrets.token_hex(20)
        admin.set_password(self.name, replacement)
        self.assertFalse(self.db.valid(third))
        self.assertIsNone(self.db.authenticate(self.name, self.password))
        self.assertTrue(self.db.valid(self.db.authenticate(self.name, replacement)))

    def test_change_during_password_check_cannot_issue_stale_access(self):
        original = accounts._digest

        def interrupted(password, salt):
            Accounts(self.path).set_role(self.name, "observer")
            return original(password, salt)

        with patch.object(accounts, "_digest", side_effect=interrupted):
            self.assertIsNone(self.db.authenticate(self.name, self.password))

    def test_invalid_and_ambiguous_accounts(self):
        for bad in ("", " a", "x\ny", "a" * 33, "<local-admin>", "a/b", self.name):
            with self.assertRaises(ValueError):
                self.db.add(bad, "operator", self.password)
        with self.assertRaises(ValueError):
            self.db.add("test", "admin", self.password)
        with self.assertRaises(ValueError):
            self.db.set_password(self.name, "too short")
        with self.assertRaises(ValueError):
            self.db.set_enabled("unknown", True)
        self.assertIsNone(self.db.authenticate(None, self.password))
        self.assertIsNone(self.db.authenticate(self.name, []))

    def test_admin_cli_never_prints_password(self):
        def cli(*args):
            p = subprocess.run([sys.executable, "-B", accounts.__file__, "--db", self.path, *args],
                               capture_output=True, text=True, check=True)
            self.assertNotIn(self.password, p.stdout + p.stderr)
            return p.stdout

        password_file = self.path.with_suffix(".key")
        password_file.write_text(self.password + "\n")
        cli("add", "lead", "supervisor", "--password-file", password_file)
        self.assertEqual(self.db.authenticate("lead", self.password).role, "supervisor")
        cli("role", "lead", "observer")
        cli("disable", "lead")
        self.assertEqual(next(u for u in json.loads(cli("list")) if u["username"] == "lead")["enabled"], 0)
        cli("enable", "lead")
        cli("password", "lead", "--password-file", password_file)
        self.assertEqual(json.loads(cli("audit"))[0]["action"], "password")


if __name__ == "__main__":
    unittest.main(verbosity=2)
