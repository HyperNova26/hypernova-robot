# SPDX-License-Identifier: Apache-2.0
"""Pin the local source tree and completed SIM stages. Verification never runs archived code."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess


# Both virtual bridges are built for each mode, even on a receive-only L3 check.
BRIDGE_PROGRAMS = ("loop_bridge", "loop_bridge_l3")


def sha(path):
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"expected a regular evidence file: {path}")
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def sources(root):
    # Include new files before a milestone commit. Exclude build outputs, scratch
    # files and docs. The reference export and data are verified by sim_bundle.
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True).strip()

    paths = ("firmware/hn_control", "firmware/hn_link", "runtime", "policies", "ros_pkgs", "tools")
    names = git("ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", *paths)
    # The index still lists files deleted in an uncommitted cleanup. Record
    # their absence explicitly so a file restored during the run also fails.
    missing = git("ls-files", "-z", "--deleted", "--", *paths)
    removed = {p for p in missing.split("\0") if p and not p.endswith(".md")}
    files = {s: sha(root/s) for s in names.split("\0") if s and s not in removed and not s.endswith(".md")}
    if "tools/verify_sim.py" not in files:
        raise ValueError("missing SIM sources")
    return dict(head=git("rev-parse", "HEAD"), files=files, removed=sorted(removed))


def index(root, patterns):
    """Hash trial evidence as its producer exits, before later stages can replace it."""
    entries = {}
    for pattern in patterns:
        paths = [p for p in root.glob(pattern) if not p.is_dir()]
        if not paths:
            raise ValueError(f"no evidence for {pattern}")
        for path in paths:
            if path.resolve() != path.absolute():
                raise ValueError(f"indirect evidence: {path}")
            entries[str(path.relative_to(root))] = sha(path)
    return entries


def check(root, files):
    if not files:
        raise ValueError("empty evidence index")
    for name, expected in files.items():
        path = root / name
        if (not name or Path(name).is_absolute() or ".." in Path(name).parts
                or path.resolve() != path.absolute() or sha(path) != expected):
            raise ValueError(f"changed evidence: {name}")


def verify(root, expected):
    root = root.resolve()
    report = root/"summary.json"
    if sha(report) != expected:
        raise ValueError("summary fingerprint mismatch")
    summary = json.loads(report.read_bytes())
    if (summary.get("checks_passed") is not True or summary.get("simulation_only") is not True
            or summary.get("hardware_approved") is not False or summary.get("acceptance") != "HELD"):
        raise ValueError("expected completed SIM checks with approval withheld")
    manifest = root/"evidence.json"
    if sha(manifest) != summary["evidence_sha256"]:
        raise ValueError("evidence index mismatch")
    files = json.loads(manifest.read_bytes())
    check(root, files)
    return len(files)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("--sha256", required=True, help="summary digest saved when the SIM run finished")
    args = parser.parse_args()
    try:
        count = verify(args.root, args.sha256)
    except (OSError, KeyError, ValueError, TypeError) as exc:
        parser.exit(1, f"Rejected SIM report: {exc}\n")
    print(f"Verified {count} recorded files. Acceptance HELD. No binaries executed.")
