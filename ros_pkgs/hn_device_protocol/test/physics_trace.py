#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""HYPER v1의 합성 평지 보행을 IF-12 재생 시험용으로 내보냅니다. ROS와 장치를 사용하지 않습니다.

M1의 소스 트리, actor.npz, flat/scene/scene.xml을 준비한 뒤 실행합니다.
    python3 -B physics_trace.py --root "$work" --out "$work/trace.txt"

한 행은 0부터 시작하는 정책 스텝과 정책 순서로 나열한 12개 관절입니다.
각 관절은 이름, 목표각(rad), 목표 각속도(rad/s), 피드포워드 토크(N·m),
Kp(N·m/rad), Kd(N·m·s/rad), 측정각(rad), 측정 각속도(rad/s) 순서입니다.
q와 qd는 목표 qt를 적용하기 직전의 MuJoCo 관절 상태입니다.
actuator_model.DCMotor의 식은 Kp * (qt - q) - Kd * qd이므로 목표 각속도와
피드포워드 토크는 모두 0입니다. tau_prev는 직전 하위 스텝의 토크 절댓값이므로 사용하지 않습니다.
"""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np


STEPS = 200


def simulate(root, io, trace):
    # M1과 같은 접촉·적분 설정에서 경유점 없이 0.5 m/s 직진을 요청합니다.
    command = [
        sys.executable, "-B", "policies/route_walk/play_mujoco.py",
        "--yaml", str(io.path), "--actor", "actor.npz", "--scene", "flat/scene/scene.xml",
        "--urdf", io.urdf, "--visuals", "0", "--self-collision", "1", "--headless",
        "--substeps", "4", "--solref", "0.002,1", "--solimp", "0.99,0.999,0.001",
        "--start", "0,0", "--vmax", "0.5", "--max-steps", str(STEPS), "--trace", str(trace),
    ]
    env = {**os.environ, "MUJOCO_GL": "disable", "OPENBLAS_NUM_THREADS": "1"}
    subprocess.run(command, cwd=root, env=env, check=True, timeout=120)


def read_trace(trace, io):
    meta = json.loads(Path(f"{trace}.json").read_text(encoding="utf-8"))
    columns = meta["columns"]
    if (meta["dtype"] != "float32" or len(columns) != len(set(columns))
            or tuple(meta["joints"]) != io.joints or len(io.joints) != 12
            or meta["policy_dt_s"] != io.policy_dt or io.policy_dt != 0.02):
        raise ValueError("정책 순서, 주기 또는 trace 형식이 일치하지 않습니다.")
    if trace.stat().st_size != STEPS * len(columns) * np.dtype(np.float32).itemsize:
        raise ValueError(f"MuJoCo trace가 {STEPS}스텝과 일치하지 않습니다.")
    rows = np.fromfile(trace, dtype=np.float32).reshape(STEPS, len(columns))
    if not np.array_equal(rows[:, columns.index("step")], np.arange(STEPS)):
        raise ValueError("스텝 누락 또는 순서 오류가 있습니다.")

    def joints(prefix):
        return rows[:, [columns.index(f"{prefix}{i}") for i in range(len(io.joints))]]

    target, q, dq = joints("qt"), joints("q"), joints("qd")
    vx = rows[:, columns.index("vx_b")]
    if not all(np.isfinite(v).all() for v in (target, q, dq, vx, io.kp, io.kd)):
        raise ValueError("정책 또는 물리 상태에 유한하지 않은 값이 있습니다.")
    if not np.array_equal(target, [io.decode_action(a) for a in joints("a")]):
        raise ValueError("기록된 관절 목표가 정책 행동의 변환 결과와 다릅니다.")
    # 시작 직후의 낙하와 착지만으로 보행 검사를 통과하지 않게 합니다.
    mean_vx = float(vx[50:].mean())
    if mean_vx <= 0.05 or min(np.ptp(v[50:], axis=0).max() for v in (q, target)) <= 0.1:
        raise ValueError("첫 1초 이후 전진 또는 관절 움직임이 충분하지 않습니다.")
    return target, q, dq, mean_vx


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True, help="M1 시뮬레이션 작업 경로")
    parser.add_argument("--out", type=Path, required=True, help="새로 만들 재생 파일")
    args = parser.parse_args()
    root = args.root.resolve()
    sys.path.insert(0, str(root / "policies/route_walk"))
    from policy_io import load_policy_io

    io = load_policy_io(root / "policies/urdf_v1/policy_io.yaml")
    with tempfile.TemporaryDirectory() as scratch:
        trace = Path(scratch) / "policy.bin"
        simulate(root, io, trace)
        target, q, dq, mean_vx = read_trace(trace, io)

    # float32의 원래 값을 복원할 수 있도록 유효숫자 9자리로 씁니다. 한계 검사는 재생 측에서 합니다.
    with args.out.open("x", encoding="utf-8") as output:
        for step in range(STEPS):
            fields = [str(step)]
            for i, name in enumerate(io.joints):
                fields.extend((name, f"{target[step, i]:.9g}", "0", "0", str(io.kp), str(io.kd),
                               f"{q[step, i]:.9g}", f"{dq[step, i]:.9g}"))
            print(*fields, file=output)
    print(f"MuJoCo {STEPS} steps, 12 joints, mean vx after 1 s = {mean_vx:.3f} m/s, {args.out}")


if __name__ == "__main__":
    main()
