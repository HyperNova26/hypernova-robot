# SPDX-License-Identifier: Apache-2.0
"""Native L3 boundary checks without ROS, cross compilers or EE branch history."""
import json
from pathlib import Path
import runpy
import subprocess
import sys

import pytest

HERE = Path(__file__).resolve().parents[1] / "hn_sim/l3"
ROOT = HERE.parents[2]
LINK = ROOT / "firmware/hn_link"
READER = ROOT / "runtime/jetson/l3"
CC = ["cc", "-std=c11", "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-I", LINK / "include"]


@pytest.fixture
def verifier(monkeypatch):
    monkeypatch.setattr(sys, "path", [str(HERE), *sys.path])
    return runpy.run_path(str(HERE / "verify.py"))


def test_register_sample_requires_complete_matching_evidence(tmp_path, verifier):
    verify, digest = verifier["register_sample"], verifier["digest"]
    blob = bytes(1200)
    assert verify(tmp_path, blob) == (None, blob)
    rx, arm = tmp_path/"rx", tmp_path/"arm"
    rx.mkdir()
    with pytest.raises(ValueError, match="missing register RX build"):
        verify(tmp_path, blob)
    arm.mkdir()
    (arm/"go.bin").write_bytes(bytes(576))
    (rx/"rx.bin").write_bytes(b"test image")
    (rx/"if12.bin").write_bytes(blob)
    report = dict(simulated_mmio=True, physical_authorization=False, tx_frames=0, axes=12,
                  common_feedback=True, reference_match=True, reset_verified=True,
                  duplicate_rejected=True, crc_rejected=True, silence_timeout=True,
                  missing_axis_rejected=True, silent_lane_rejected=True, timer_wrap=True,
                  motion_allowed=False, restart_allowed=False, go_frames=36, if12_frames=15,
                  image_sha256=digest(rx/"rx.bin"), go_sha256=digest(arm/"go.bin"),
                  if12_sha256=digest(rx/"if12.bin"))
    for field, value in (("image_sha256", ""), ("go_sha256", ""), ("if12_sha256", ""),
                         ("tx_frames", 1), ("motion_allowed", True), ("restart_allowed", 0),
                         ("common_feedback", False), ("missing_axis_rejected", False),
                         ("silence_timeout", False), ("reset_verified", False)):
        (rx/"report.json").write_text(json.dumps({**report, field: value}))
        with pytest.raises(ValueError, match="unverified register"):
            verify(tmp_path, blob)
    (rx/"report.json").write_text(json.dumps(report))
    assert verify(tmp_path, blob) == (report, blob)
    with pytest.raises(ValueError, match="differs"):
        verify(tmp_path, b"\x01"+blob[1:])
    (rx/"recorded.canfd").write_bytes(blob)
    with pytest.raises(ValueError, match="stale"):
        verify(tmp_path, blob)


def test_single_leg_evidence_is_separate_and_matches_real_slots(tmp_path, verifier):
    verify, digest = verifier["leg_diagnostic"], verifier["digest"]
    rx, arm = tmp_path/"rx", tmp_path/"arm"
    rx.mkdir()
    arm.mkdir()
    (arm/"go.bin").write_bytes(bytes(576))
    (rx/"rx.bin").write_bytes(b"normal")
    blob = bytes(i % 251 for i in range(1200))
    with pytest.raises(ValueError, match="missing leg"):
        verify(tmp_path, blob)
    (rx/"leg.bin").write_bytes(b"leg")
    samples = b"".join(blob[offset:offset+30] for start in (126, 206, 286, 366)
                       for offset in range(start, len(blob), 400))
    (rx/"leg-samples.bin").write_bytes(samples)
    report = dict(simulated_mmio=True, physical_authorization=False, tx_frames=0, if12_frames=0,
                  motion_allowed=False, restart_allowed=False, axes=3, go_frames=36,
                  legs=["FL", "FR", "RL", "RR"], masks=[7, 56, 448, 3584], mask_trace=[448, 192, 0],
                  reference_match=True, reset_verified=True, duplicate_rejected=True, timer_wrap=True,
                  silence_timeout=True, missing_axis_rejected=True, crc_rejected=True,
                  session_rejected=True, wrong_lane_rejected=True, normal_requires_all_axes=True,
                  image_sha256=digest(rx/"leg.bin"), samples_sha256=digest(rx/"leg-samples.bin"),
                  go_sha256=digest(arm/"go.bin"))
    for field, value in (("if12_frames", 1), ("axes", 12), ("motion_allowed", 0),
                         ("image_sha256", digest(rx/"rx.bin")), ("normal_requires_all_axes", False)):
        (rx/"leg.json").write_text(json.dumps({**report, field: value}))
        with pytest.raises(ValueError, match="unverified leg"):
            verify(tmp_path, blob)
    (rx/"leg.json").write_text(json.dumps(report))
    assert verify(tmp_path, blob) == report
    (rx/"leg-samples.bin").write_bytes(samples[90:]+samples[:90])
    with pytest.raises(ValueError, match="differs"):
        verify(tmp_path, blob)


@pytest.mark.parametrize("match", [True, False])
def test_register_recording_checks_replay_bytes(tmp_path, verifier, monkeypatch, match):
    rx, go = tmp_path/"rx", tmp_path/"recorded.go"
    rx.mkdir()
    go.write_bytes(bytes(192))
    expected = bytes(400)

    def emulate(command, *, check):
        assert check and command == [sys.executable, "-B", ROOT/"firmware/hn_control/boards/l3/rx/emulate.py",
                                     "--replay", rx, go, rx/"recorded.canfd"]
        command[-1].write_bytes(expected if match else expected[:-1]+b"\x01")

    monkeypatch.setattr(subprocess, "run", emulate)
    if match:
        assert verifier["register_recording"](tmp_path, go, expected) == expected
    else:
        with pytest.raises(ValueError, match="differs"):
            verifier["register_recording"](tmp_path, go, expected)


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
