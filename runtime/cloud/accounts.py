# SPDX-License-Identifier: Apache-2.0
"""Local administration and persistent identities for the MOCK console."""
import argparse
from contextlib import closing, contextmanager
from dataclasses import dataclass
from getpass import getpass
import hashlib
import json
from pathlib import Path
import re
import secrets
import sqlite3
import time


ROLES = ("observer", "operator", "supervisor")
FAILURES, BACKOFF = 5, 30
ADMIN = "<local-admin>"  # Not a possible username.


@dataclass(frozen=True)
class Identity:
    username: str
    role: str
    revision: int


def _name(value):
    # Restrict log and UI identities to visible letters, digits and separators.
    return isinstance(value, str) and re.fullmatch(r"[\w][\w.-]{0,31}", value) is not None


def _password(value):
    return isinstance(value, str) and 12 <= len(value) <= 256 and value.isprintable() and bool(value.strip())


def _digest(password, salt):
    if not _password(password):
        raise ValueError("Password must contain 12–256 printable characters")
    return hashlib.scrypt(password.encode(), salt=salt, n=2**15, r=8, p=3, maxmem=64 * 1024**2, dklen=32)


def _record(db, actor, action, target=""):
    db.execute("INSERT INTO audit(at,actor,action,target) VALUES(?,?,?,?)",
               (int(time.time()), actor, action, target))


class Accounts:
    """Every operation uses its own short transaction, including CLI changes while serving."""

    def __init__(self, path):
        self.path = Path(path).absolute()
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path.touch(mode=0o600, exist_ok=True)
        self.path.chmod(0o600)
        with self._db() as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS users(
                    username TEXT PRIMARY KEY, role TEXT NOT NULL, enabled INTEGER NOT NULL DEFAULT 1,
                    revision INTEGER NOT NULL DEFAULT 1, salt BLOB NOT NULL, digest BLOB NOT NULL,
                    failures INTEGER NOT NULL DEFAULT 0, retry_at INTEGER NOT NULL DEFAULT 0);
                CREATE TABLE IF NOT EXISTS audit(
                    id INTEGER PRIMARY KEY, at INTEGER NOT NULL, actor TEXT NOT NULL,
                    action TEXT NOT NULL, target TEXT NOT NULL);
            """)

    @contextmanager
    def _db(self):
        with closing(sqlite3.connect(self.path, timeout=1)) as db, db:
            db.row_factory = sqlite3.Row
            yield db

    def add(self, username, role, password):
        if not _name(username) or role not in ROLES:
            raise ValueError("Invalid username or role")
        salt = secrets.token_bytes(16)
        digest = _digest(password, salt)
        with self._db() as db:
            try:
                db.execute("INSERT INTO users(username,role,salt,digest) VALUES(?,?,?,?)",
                           (username, role, salt, digest))
            except sqlite3.IntegrityError:
                raise ValueError("Account already exists") from None
            _record(db, ADMIN, "add." + role, username)

    def _change(self, username, action, assignment, *values):
        if not _name(username):
            raise ValueError("Invalid username")
        with self._db() as db:
            # The SQL fragments are constants from the three setters below.
            changed = db.execute(f"UPDATE users SET {assignment}, revision=revision+1 WHERE username=?",
                                 (*values, username))
            if not changed.rowcount:
                raise ValueError("Unknown account")
            _record(db, ADMIN, action, username)

    def set_password(self, username, password):
        salt = secrets.token_bytes(16)
        self._change(username, "password", "salt=?, digest=?, failures=0, retry_at=0", salt, _digest(password, salt))

    def set_role(self, username, role):
        if role not in ROLES:
            raise ValueError("Invalid role")
        self._change(username, "role." + role, "role=?", role)

    def set_enabled(self, username, enabled):
        if type(enabled) is not bool:
            raise ValueError("Expected a boolean")
        self._change(username, "enable" if enabled else "disable", "enabled=?", enabled)

    def list(self):
        with self._db() as db:
            return [dict(row) for row in db.execute(
                "SELECT username, role, enabled, revision, retry_at FROM users ORDER BY username")]

    def audit(self, actor, action, target=""):
        if not all(isinstance(v, str) and v.isprintable() and len(v) <= 64 for v in (actor, action, target)):
            raise ValueError("Invalid audit label")
        with self._db() as db:
            _record(db, actor, action, target)

    def history(self, limit=100):
        if type(limit) is not int or not 1 <= limit <= 1000:
            raise ValueError("Expected a limit in 1..1000")
        with self._db() as db:
            return [dict(row) for row in db.execute("SELECT * FROM audit ORDER BY id DESC LIMIT ?", (limit,))]

    def valid(self, identity):
        if not isinstance(identity, Identity) or identity.role not in ROLES:
            return False
        with self._db() as db:
            return bool(db.execute("SELECT 1 FROM users WHERE username=? AND role=? AND revision=? AND enabled=1",
                                   (identity.username, identity.role, identity.revision)).fetchone())

    def authenticate(self, username, password):
        if not _name(username):
            return None
        with self._db() as db:
            row = db.execute("SELECT * FROM users WHERE username=?", (username,)).fetchone()
            if row and row["retry_at"] > time.time():
                return None
            # Run the expensive check without holding a SQLite write lock. Unknown
            # names incur the same work and are never copied into persistent logs.
            actual = _digest(password, row["salt"] if row else bytes(16)) if _password(password) else None
            if not row or row["enabled"] != 1 or row["role"] not in ROLES:
                return None
            db.execute("BEGIN IMMEDIATE")
            current = db.execute("SELECT failures, retry_at FROM users WHERE username=? AND revision=?",
                                 (username, row["revision"])).fetchone()
            now = time.time()
            if not current or current["retry_at"] > now:
                return None
            authenticated = actual is not None and secrets.compare_digest(actual, row["digest"])
            count = 0 if authenticated else current["failures"] + 1
            blocked = count >= FAILURES
            db.execute("UPDATE users SET failures=?, retry_at=? WHERE username=?",
                       (0 if blocked else count, now + BACKOFF if blocked else 0, username))
            _record(db, username, "login" if authenticated else "login.blocked" if blocked else "login.denied")
            if authenticated:
                return Identity(username, row["role"], row["revision"])
            return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", type=Path, required=True)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("add", "password", "role", "enable", "disable", "list", "audit"):
        command = commands.add_parser(name)
        if name not in ("list", "audit"):
            command.add_argument("username")
        if name in ("add", "role"):
            command.add_argument("role", choices=ROLES)
        if name in ("add", "password"):
            command.add_argument("--password-file", type=Path, help="UTF-8 file with one password")
    args = parser.parse_args()
    try:
        accounts = Accounts(args.db)
        if args.command in ("add", "password"):
            if args.password_file:
                password = args.password_file.read_text(encoding="utf-8").removesuffix("\n")
            else:
                password = getpass("New password: ")
                if password != getpass("Confirm password: "):
                    parser.error("Passwords do not match")
            if args.command == "add":
                accounts.add(args.username, args.role, password)
            else:
                accounts.set_password(args.username, password)
        elif args.command == "role":
            accounts.set_role(args.username, args.role)
        elif args.command in ("enable", "disable"):
            accounts.set_enabled(args.username, args.command == "enable")
        else:
            entries = accounts.history() if args.command == "audit" else accounts.list()
            print(json.dumps(entries, ensure_ascii=False, indent=2))
    except (ValueError, OSError, sqlite3.Error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
