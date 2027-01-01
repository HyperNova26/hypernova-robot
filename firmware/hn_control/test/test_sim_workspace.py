# SPDX-License-Identifier: Apache-2.0
"""Exercise offline build discovery without compiling or starting a node."""
from pathlib import Path
import subprocess

import pytest


HERE = Path(__file__).resolve().parent


def workspace(tmp_path, command):
    return subprocess.run(
        ["bash", "-eo", "pipefail", "-c", 'source "$1"\n' + command, "sim", HERE / "sim_workspace.sh"],
        cwd=tmp_path, text=True, capture_output=True,
    )


def test_nested_workspace_ignores_foreign_log_paths(tmp_path):
    (tmp_path / "relative dir").mkdir()
    (tmp_path / "verify_sim.sh").write_text("""\
set -e
test "$1" = --physics
echo "M22 build and reports: /foreign"
echo "M2 build and logs: /another"
mkdir -p "$TMPDIR/hn-m22.12345678/hn-link.87654321"
""")
    result = workspace(tmp_path, """
export TMPDIR="relative dir"
work=$(hn_new_sim_workspace m28)
hn_build_control_sim "$PWD" "$work"
test "$build" = "$work/hn-m22.12345678"
test "$assets" = "$build/hn-link.87654321"
test -s "$work/m22.log"
echo "$assets"
""")
    assert result.returncode == 0, result.stderr
    assert Path(result.stdout.splitlines()[-1]).is_relative_to(tmp_path / "relative dir")


@pytest.mark.parametrize("case", ["missing", "file", "symlink", "duplicate"])
def test_invalid_nested_build_rejected(tmp_path, case):
    child = tmp_path / "hn-m22.12345678"
    if case == "file":
        child.touch()
    elif case == "symlink":
        child.symlink_to(tmp_path)
    elif case == "duplicate":
        child.mkdir()
        (tmp_path / "hn-m22.87654321").mkdir()
    result = workspace(tmp_path, 'hn_sim_child_dir "$PWD" m22')
    assert result.returncode == 1 and not result.stdout
    assert "Expected one hn-m22 build" in result.stderr
