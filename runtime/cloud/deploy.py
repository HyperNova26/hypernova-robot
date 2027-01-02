#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run either end of one HYPER simulation link from the same TOML profile."""
import argparse
import asyncio
from dataclasses import dataclass
from ipaddress import IPv4Address
import os
from pathlib import Path
import ssl
import tomllib

from common import console_origin, read_key


@dataclass(frozen=True)
class RelaySettings:
    bind: str
    port: int
    data_dir: Path
    cert_file: Path
    key_file: Path
    device_key_file: Path


@dataclass(frozen=True)
class RobotSettings:
    data_dir: Path
    device_key_file: Path
    ca_file: Path | None
    sim_port: int | None


@dataclass(frozen=True)
class Profile:
    mode: str
    network: str
    origin: str
    relay: RelaySettings
    robot: RobotSettings

    @property
    def robot_url(self):
        return "wss://" + console_origin(self.origin).netloc + "/v1/robot"


def fields(table, required, optional=()):
    if not isinstance(table, dict) or not set(required) <= table.keys() <= set(required) | set(optional):
        raise ValueError("Missing or unknown settings. Expected " + ", ".join(sorted(required))
                         + (" and optionally " + ", ".join(optional) if optional else ""))


def port(value):
    if type(value) is not int or not 1 <= value <= 65535:
        raise ValueError("Expected a TCP port from 1 to 65535")
    return value


def load(path):
    """Validate both roles without requiring either host to hold the other's files."""
    path = Path(path).absolute()
    with path.open("rb") as stream:
        spec = tomllib.load(stream)
    fields(spec, {"version", "mode", "network", "origin", "relay", "robot"})
    if type(spec["version"]) is not int or spec["version"] != 1:
        raise ValueError("Expected deployment version 1")
    mode, network, origin = spec["mode"], spec["network"], spec["origin"]
    if mode not in ("MOCK", "SIM") or network not in ("loopback", "published"):
        raise ValueError("Expected MOCK or SIM and an explicit loopback or published network")
    public = console_origin(origin)
    server, client = spec["relay"], spec["robot"]
    fields(server, {"bind", "port", "cert_file", "key_file", "device_key_file", "data_dir"})
    fields(client, {"data_dir", "device_key_file"} | ({"sim_port"} if mode == "SIM" else set()), ("ca_file",))
    bind, listen = server["bind"], port(server["port"])
    if not isinstance(bind, str) or IPv4Address(bind).is_multicast:
        raise ValueError("Expected a local IPv4 bind address")
    if network == "loopback" and (bind != "127.0.0.1" or public.hostname != bind or (public.port or 443) != listen):
        raise ValueError("Loopback requires matching 127.0.0.1 addresses and ports")
    gateway = port(client["sim_port"]) if mode == "SIM" else None
    if gateway is not None and (gateway < 1024 or
            (public.hostname in ("127.0.0.1", "localhost") and public.port == gateway)):
        raise ValueError("Expected a separate unprivileged local SIM gateway port")

    def file(table, key):
        name = table[key]
        if not isinstance(name, str) or not name.strip() or name.startswith("~") or "\x00" in name:
            raise ValueError("Expected a path relative to the profile or an absolute path for " + key)
        return path.parent / name

    relay = RelaySettings(bind, listen, file(server, "data_dir"), file(server, "cert_file"),
                          file(server, "key_file"), file(server, "device_key_file"))
    robot = RobotSettings(file(client, "data_dir"), file(client, "device_key_file"),
                          file(client, "ca_file") if "ca_file" in client else None, gateway)
    return Profile(mode, network, origin, relay, robot)


def private_file(path):
    if not path.is_file() or path.stat().st_mode & 0o077:
        raise ValueError("Device keys and TLS private keys must be private files (chmod 600)")


def start(profile, role, *, check=False):
    # Import only the selected application. A standalone relay has no robot or ROS dependencies.
    settings = getattr(profile, role)
    private_file(settings.device_key_file)
    key = read_key(settings.device_key_file)
    if role == "relay":
        from relay import serve, server_tls
        private_file(settings.key_file)
        tls = server_tls(settings.cert_file, settings.key_file)
    else:
        from robot import run
        from yarl import URL
        tls = ssl.create_default_context(cafile=settings.ca_file)
    directory = settings.data_dir
    parent = directory
    while not parent.exists():
        parent = parent.parent
    if not parent.is_dir() or not os.access(parent, os.W_OK | os.X_OK):
        raise ValueError("Data directory is not writable")
    if check:
        return
    if role == "relay":
        serve(settings.bind, settings.port, profile.origin, key, directory, profile.mode, tls,
              published=profile.network == "published")
    else:
        asyncio.run(run(URL(profile.robot_url), tls, key, directory, settings.sim_port))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("role", choices=("validate", "relay", "robot"))
    parser.add_argument("--check", action="store_true", help="Check local role files without opening sockets")
    args = parser.parse_args()
    try:
        profile = load(args.config)
        if args.role != "validate":
            start(profile, args.role, check=args.check)
        if args.check or args.role == "validate":
            print(f"OK {args.role} {profile.mode} {profile.network} {profile.origin} (offline)")
    except tomllib.TOMLDecodeError:
        parser.error("Invalid TOML deployment file")
    except (OSError, ValueError, ImportError) as exc:
        parser.error(str(exc))
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
