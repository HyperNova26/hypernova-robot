# SPDX-License-Identifier: Apache-2.0
"""Nav2 연결(G-009)의 정지 처리 시험: 명령 0이 이어지면 기본 자세로 서고, 명령이 오면 바로 정책 출력으로 돌아가는지 봅니다.

  ./docker/hn sim bash -c 'cd /workspace/hypernova && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 /opt/hn-venv/bin/python -m pytest -p no:cacheprovider -q tests/route_walk'
"""
from __future__ import annotations

import sys
import types
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "policies" / "route_walk"))

import state_scenarios  # noqa: E402
from hn_robot_state import DEFAULT_CONFIG_PATH, load_thresholds  # noqa: E402  (state_scenarios가 경로를 넣음)
from policy_io import load_policy_io  # noqa: E402

IO = load_policy_io(REPO / "policies" / "urdf_v1" / "policy_io.yaml")
DEFAULT = IO.default_pos.astype(np.float64)
Q_POLICY = DEFAULT + 0.3          # 정책이 내는 걷는 자세(기본 자세와 다름)
WALK, IDLE = np.array([0.5, 0.0, 0.0]), np.zeros(3)


def _run(after=0.5, ramp=0.5):
    run = state_scenarios.Run.__new__(state_scenarios.Run)
    run.a = types.SimpleNamespace(nav_stand_after=after, nav_stand_ramp=ramp)
    run.cfg, run.io, run.active = load_thresholds(DEFAULT_CONFIG_PATH), IO, {}
    run._idle_since, run._stand_w, run.t = None, 0.0, 0.0
    return run, types.SimpleNamespace(io=IO, last_action=np.zeros(len(IO.joints), np.float32))


def _steps(run, rs, cmd, seconds):
    q = None
    for _ in range(round(seconds / IO.policy_dt)):
        q = run._nav_stand(rs, Q_POLICY.copy(), cmd)
        run.t += IO.policy_dt
    return q


def test_stands_after_idle_and_walks_again():
    run, rs = _run()
    np.testing.assert_allclose(_steps(run, rs, WALK, 2.0), Q_POLICY)          # 걷는 중: 정책 출력 그대로
    np.testing.assert_allclose(_steps(run, rs, IDLE, 0.4), Q_POLICY)          # 명령 0이 0.5 s 안 됨: 그대로
    q = _steps(run, rs, IDLE, 0.3)                                            # 옮기는 중: 정책과 기본 자세 사이
    assert np.all(q < Q_POLICY - 1e-6) and np.all(q > DEFAULT + 1e-6)
    np.testing.assert_allclose(_steps(run, rs, IDLE, 1.0), DEFAULT, atol=1e-6)  # 다 옮김: 기본 자세
    np.testing.assert_allclose(rs.last_action, 0.0, atol=1e-6)                # 정책이 보는 직전 행동도 기본 자세(0)
    np.testing.assert_allclose(_steps(run, rs, WALK, IO.policy_dt), Q_POLICY)  # 명령이 오면 그 스텝부터 정책


def test_small_command_counts_as_idle_and_faults_release():
    run, rs = _run()
    np.testing.assert_allclose(_steps(run, rs, np.array([0.03, 0.0, 0.02]), 2.0), DEFAULT, atol=1e-6)  # 판정기 정지 기준(0.05) 아래
    run.active = {"collapse": {}}                                             # 다리 자세를 바꾸는 고장이 있으면 정책(고장 덮어쓰기)에 맡김
    np.testing.assert_allclose(_steps(run, rs, IDLE, IO.policy_dt), Q_POLICY)


def test_stand_options():
    # 기본은 켬(0.5 s, 0.5 s). 0이면 act()가 _nav_stand를 부르지 않고 정책이 계속 걷습니다
    args, _ = state_scenarios.parse_args(["--player", "play_mujoco.py", "--ros", "--nav", "--nav-stand-after", "0", ":::"])
    assert args.nav_stand_after == 0.0
    args, _ = state_scenarios.parse_args(["--player", "play_mujoco.py", "--ros", "--nav", ":::"])
    assert args.nav_stand_after == 0.5 and args.nav_stand_ramp == 0.5
