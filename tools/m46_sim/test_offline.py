# SPDX-License-Identifier: Apache-2.0
"""Native L3 boundary checks without ROS, cross compilers or EE branch history."""
import json
from pathlib import Path
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
LINK = ROOT / "firmware/hn_link"
READER = ROOT / "runtime/jetson/l3"
CC = ["cc", "-std=c11", "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-I", LINK / "include"]


@pytest.mark.parametrize("flags", [[], ["-DHN_L3_OBSERVER"], ["-DHN_L3_SIM_DRIVE"]],
                         ids=["drive", "observer", "l3_sim"])
def test_board_contract(tmp_path, flags):
    binary = tmp_path / "contract"
    subprocess.run([*CC, *flags, HERE / "contract.c", LINK / "src/mapping.c", LINK / "src/codec.c",
                    "-o", binary], check=True)
    subprocess.run([binary], check=True)


def test_drive_receiver_excluded():
    result = subprocess.run([*CC, "-DHN_L3_OBSERVER", "-fsyntax-only", LINK / "src/receiver.c"],
                            capture_output=True, text=True)
    assert result.returncode and "must not link the command receiver" in result.stderr


def test_controller_cannot_share_observer_build():
    result = subprocess.run([*CC, "-DHN_L3_OBSERVER", "-DHN_L3_SIM_DRIVE", "-fsyntax-only",
                             LINK / "src/codec.c"], capture_output=True, text=True)
    assert result.returncode and "separate images" in result.stderr


def test_observer_process(tmp_path):
    binary = tmp_path / "reader"
    control = ROOT / "firmware/hn_control"
    subprocess.run([sys.executable, "-B", ROOT / "tools/generate_hn_sim_limits.py",
                    tmp_path / "hn_sim_limits.h"], check=True)
    subprocess.run([*CC, "-DHN_L3_OBSERVER", "-I", control / "include", "-I", tmp_path,
                    READER / "observer.c", LINK / "src/codec.c", control / "src/hn_sim_guard.c",
                    "-o", binary], check=True)
    report = json.loads(subprocess.check_output([sys.executable, "-IB", READER / "check.py", binary]))
    assert report["checks"] >= 84 and report["simulation_only"] is True
    assert report["hardware_approved"] is False and report["tx_frames"] == 0
    # The quick, native-only suite must cover a connected but silent writer.
    # communicate() would close stdin and test EOF instead.
    with subprocess.Popen([binary, "--stream", "123", "456", "1"], stdin=subprocess.PIPE,
                          stdout=subprocess.PIPE) as child:
        try:
            assert child.wait(timeout=3) == 1
            terminal = json.loads(child.stdout.read())
        finally:
            if child.poll() is None:
                child.kill()
    assert terminal["event"] == "REJECT" and terminal["reason"] == "TIMEOUT"
    assert terminal["valid"] is False and terminal["complete"] == 0 and "axes" not in terminal
    assert terminal["motion_allowed"] is terminal["restart_allowed"] is False and terminal["tx_frames"] == 0
