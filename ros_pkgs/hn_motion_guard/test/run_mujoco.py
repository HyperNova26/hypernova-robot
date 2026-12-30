#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""HYPER v1 합성 평지에서 정책과 M1을 함께 실행합니다. 준비 절차는 README를 참조합니다."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from rosgraph_msgs.msg import Clock
from sim_support import SimDevices, require_local_domain, start_monitor, terminate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, required=True, help="시뮬레이터 소스 루트")
    parser.add_argument("--actor", type=Path, required=True)
    parser.add_argument("--scene", type=Path, required=True)
    parser.add_argument("--scenario", choices=["baseline", "stale", "collapse"], default="baseline")
    parser.add_argument("--log", type=Path, required=True, help="새로 기록할 판정 JSONL")
    args = parser.parse_args()
    require_local_domain()
    command = [
        sys.executable, "policies/route_walk/state_scenarios.py", "--player", "play_mujoco.py",
        "--ros", "--nav", "--realtime", "--until", "12", "--scenario", args.scenario, "--at", "6",
        "--expect", "stand", ":::", "--yaml", "policies/urdf_v1/policy_io.yaml",
        "--actor", str(args.actor.resolve()), "--scene", str(args.scene.resolve()),
        "--urdf", "description/hn_v1_hyper/hypernova_hyper.urdf", "--visuals", "0",
        "--self-collision", "1", "--headless", "--substeps", "4", "--solref", "0.002,1",
        "--solimp", "0.99,0.999,0.001", "--start", "0,0", "--waypoints", "1,0;2,0",
    ]
    with ExitStack() as stack:
        trace = stack.enter_context(args.log.open("x", encoding="utf-8"))
        rclpy.init(args=[])
        stack.callback(rclpy.try_shutdown)
        node = rclpy.create_node("m1_physics_probe", enable_rosout=False, start_parameter_services=False)
        stack.callback(node.destroy_node)
        devices = SimDevices(node)
        node.create_subscription(Clock, "/clock", lambda msg: devices.publish(msg.clock), 10)
        samples = []

        def observe(msg):
            t = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            row = {item.key: item.value for item in msg.status[0].values}
            if not samples or row["reason"] != samples[-1][1]["reason"]:
                print(f"{t:.2f}s {row['reason']} stop={row['stop_confirmed']}", flush=True)
            trace.write(json.dumps({"sim_time_s": t, **row}) + "\n")
            samples.append((t, row))

        node.create_subscription(DiagnosticArray, "/sim/guard/diagnostics", observe, 10)
        monitor = start_monitor(stack)
        player = subprocess.Popen(command, cwd=args.root, env={**os.environ, "MUJOCO_GL": "disable"})
        stack.callback(terminate, player)
        deadline = time.monotonic() + 35
        while player.poll() is None:
            if time.monotonic() > deadline or monitor.poll() is not None:
                raise RuntimeError("시뮬레이터 시간 초과 또는 감시 노드 종료")
            if node.count_publishers("/cmd_vel") or node.count_publishers("/sw/safety/joint_cmd"):
                raise RuntimeError("격리된 도메인에서 구동 명령 발행자 발견")
            rclpy.spin_once(node, timeout_sec=0.05)
        if player.returncode:
            raise RuntimeError(f"시뮬레이터 종료 코드 {player.returncode}")

    normal = [d for t, d in samples if 5 <= t < 6]
    after = [d for t, d in samples if 6 <= t < 11.9]
    if len(normal) < 25 or len(after) < 50 or not all(d["output_enabled"] == "false" for _, d in samples):
        raise RuntimeError("판정 누락 또는 구동 출력 활성")
    if not all(d["reason"] == "READY" and d["stop_confirmed"] == "true" for d in normal):
        raise RuntimeError(f"고장 주입 전 정상 정지 확인 실패. {args.log} 참조")
    if args.scenario == "baseline":
        if any(d["reason"] != "READY" for d in after):
            raise RuntimeError("정상 시나리오 중 오탐")
    else:
        fault = next((i for i, d in enumerate(after)
                      if d["reason"] in {"LOCOMOTION_UNSAFE", "LOCOMOTION_STALE"}), None)
        if fault is None or any(d["auto_eligible"] != "false" or d["teleop_eligible"] != "false"
                                for d in after[fault:]):
            raise RuntimeError("고장 미검출 또는 복구 중 이동 허용")
        expected_code = "6" if args.scenario == "stale" else "5"
        if not any(d["locomotion_code"] == expected_code for d in after):
            raise RuntimeError("예상한 보행 고장 상태를 관측하지 못했습니다.")
        if args.scenario == "stale" and not any(
                d["reason"] == "HELD" and d["resume_eligible"] == "true" for d in after):
            raise RuntimeError("입력 복구 후 정지·보류 확인 실패")
    print(f"PASS MuJoCo {args.scenario}, {len(samples)} samples, {args.log}")


if __name__ == "__main__":
    main()
