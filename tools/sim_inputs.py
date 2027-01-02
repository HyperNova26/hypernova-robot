# SPDX-License-Identifier: Apache-2.0
"""Prepare immutable SIM inputs from the reference commit or a source ZIP."""
import hashlib
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile

ROOT = Path(__file__).resolve().parents[1]
REFERENCE = "44c6847207db06d232d8eee19bccab473123f815"

# SHA-256 of sorted relative paths and file digests at REFERENCE. Never
# substitute local assets for a missing Git object without checking the bytes.
INPUTS = {
    "tools/map/sim_nogo_mask.py": "6a50ef09cd1da6a7ff05ea656faa084885807def9b147e1864c29f333b4c57a5",
    "ros_pkgs/hn_interfaces": "3e6d72a872aa199b5e05ee7b8f49ae35b94c780fbc2395cf424b10a11036377a",
    "ros_pkgs/hn_robot_state": "541355c360b0c39871ca85a182d6b83f2ffc86d69aa3126644cb22bf603e997f",
    "ros_pkgs/hn_nav2_sim/config/nav2_params.yaml": "de555663592aa8aa81c993959619afb67940bd803546a86d7ec43bf3305a7cb1",
    "policies/route_walk": "f49e57961f65718fb41f8d2aba58f5c873e4f45f31148513ed677f214165dcbc",
    "policies/urdf_v0": "5b7217fab6e14858e87d02e62a67b9c827de056ba7a011f13c9aa41abadd7961",
    "policies/urdf_v1": "7eb49936a11e2d694407b22f66b37381cabaaf9c7a7a26587102827dfb90e2b5",
    "description/hn_v0_go2/hypernova_go2.urdf": "98f113ae9237669807d93541d61f897a866ea68e971df80deaf2c68cab7273ce",
    "description/hn_v1_hyper": "b2e0f20677ba5b2202e60031e5eaa353af515494ed60a8fbc0e5b1182dc878d0",
    "description/hn_v1_hyper/hypernova_hyper.urdf": "667d8d3f90c3f048c45bfb6fbc0d5104e4e34b4c7212d6a07975f8fc3e82d55a",
    "sim_scenes/pair360_map_v3/checksums.json": "4aa825a5a44e2636b2b45ced1333afe05494aea511e76cb2b6946761af44316e",
    "tools/map/synthetic_hfield_scene.py": "0a78e21328105d100833adf5056bc5784753eb43a8a034981d4d98424e8347c5",
    "firmware/nucleo-g474-motor-test/include/go_m8010.h": "6378efea486793d57abc8690bf2d92b591d76cd4e98eb2bb628c912faa0ce8b9",
    "firmware/nucleo-g474-motor-test/src/go_m8010.c": "1ca5a42eb1b2eaae587e037ae65e478a4b203f327ac31ddb11e938c54fe9c4f9",
    "firmware/nucleo-g474-motor-test/test/test_go_m8010.c": "f24f2e2a1b9d4df942af80ce78185d31333584c5056fb4eb9d1ae902b3ef1304",
}


def fingerprint(base, name):
    path = base / name
    rows = sorted(path.rglob("*")) if path.is_dir() else [path]
    digest = hashlib.sha256()
    files = []
    for item in rows:
        if "__pycache__" in item.parts or item.is_dir():
            continue
        if not item.is_file() or item.resolve() != item:
            raise ValueError(f"Invalid SIM input: {item}")
        rel = item.relative_to(base)
        with item.open("rb") as stream:
            digest.update(rel.as_posix().encode() + b"\0" + hashlib.file_digest(stream, "sha256").digest())
        files.append(rel)
    return digest.hexdigest(), files


def prepare(dest, names):
    if not names or any(name not in INPUTS for name in names):
        raise ValueError(f"Unknown SIM input group: {names}")
    if (ROOT / ".git").exists() and shutil.which("git") and not subprocess.run(
        ["git", "--no-replace-objects", "cat-file", "-e", f"{REFERENCE}^{{commit}}"],
        cwd=ROOT, stderr=subprocess.DEVNULL
    ).returncode:
        with tempfile.TemporaryFile() as stream:
            subprocess.run(["git", "--no-replace-objects", "archive", REFERENCE, *names],
                           cwd=ROOT, stdout=stream, check=True)
            stream.seek(0)
            with tarfile.open(fileobj=stream) as archive:
                archive.extractall(dest, filter="data")
        return
    for name in names:
        digest, files = fingerprint(ROOT, name)
        if digest != INPUTS[name]:
            raise ValueError(f"Missing or changed SIM inputs: {name} (expected {REFERENCE})")
        for rel in files:
            (dest / rel).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / rel, dest / rel)


if __name__ == "__main__":
    try:
        prepare(Path(sys.argv[1]), sys.argv[2:])
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(f"SIM input check failed: {exc}")
