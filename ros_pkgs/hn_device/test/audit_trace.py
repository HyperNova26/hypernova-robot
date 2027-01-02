#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M2의 원본 목표각과 SIM 프로필의 개별·연동 명령 한계를 대조합니다.

측정각은 검사 대상이 아닙니다. 각도 보정이나 IF-12 양자화 전의 값으로 비교합니다.
여러 관절이 동시에 벗어난 스텝도 전체 위반 스텝 수에는 한 번만 더합니다.
"""
import argparse
import json
import math
from pathlib import Path


def audit(profile, lines):
    joints = profile["joints"]
    expected = {f"{leg}_{joint}_joint" for leg in ("FL", "FR", "RL", "RR")
                for joint in ("hip", "thigh", "calf")}
    if set(joints) != expected or profile["units"]["position"] != "rad":
        raise ValueError("12축 이름과 rad 단위를 확인하십시오.")
    for name, spec in joints.items():
        low, high = spec["command_rad"]
        if not (math.isfinite(low) and math.isfinite(high) and low <= high):
            raise ValueError(f"{name} 명령 범위 오류")
    coupling = profile["coupled_front_thigh"]
    slope, cap = coupling["slope"], coupling["command_intercept_rad"]
    if sorted(coupling["legs"]) != ["FL", "FR"] or not (math.isfinite(slope) and math.isfinite(cap)):
        raise ValueError("앞다리 연동 한계 오류")

    by_axis = dict.fromkeys(joints, 0)
    by_coupled = dict.fromkeys(coupling["legs"], 0)
    first_bad = None
    steps = bad_steps = 0
    for line in lines:
        fields = line.split()
        if len(fields) != 97 or int(fields[0]) != steps:
            raise ValueError(f"step {steps} 순번 또는 열 개수 오류")
        pose = {}
        for i in range(1, len(fields), 8):
            name = fields[i]
            values = [float(s) for s in fields[i+1:i+8]]
            if name in pose or name not in joints or not all(map(math.isfinite, values)):
                raise ValueError(f"step {steps} 관절 이름 또는 수치 오류: {name}")
            pose[name] = values[0]

        bad = False
        for name, angle in pose.items():
            low, high = joints[name]["command_rad"]
            if not low <= angle <= high:
                by_axis[name] += 1
                bad = True
                if first_bad is None:
                    first_bad = {"step": steps, "axis": name, "value_rad": angle,
                                 "min_rad": low, "max_rad": high}
        for leg in by_coupled:
            outward = pose[f"{leg}_hip_joint"] * (1 if leg == "FL" else -1)
            combined = pose[f"{leg}_thigh_joint"] + slope * max(outward, 0.0)
            if combined > cap:
                by_coupled[leg] += 1
                bad = True
                if first_bad is None:
                    first_bad = {"step": steps, "axis": f"{leg}_coupled",
                                 "value_rad": combined, "max_rad": cap}
        bad_steps += int(bad)
        steps += 1
    if steps != 200:
        raise ValueError(f"M2 기록은 200스텝이어야 합니다. 입력은 {steps}스텝입니다.")
    return {"profile_id": profile["profile_id"], "steps": steps, "bad_steps": bad_steps,
            "by_axis": by_axis, "by_coupled": by_coupled, "first_bad": first_bad}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text(encoding="utf-8"))
    with args.trace.open(encoding="utf-8") as trace:
        result = audit(profile, trace)
    with args.out.open("x", encoding="utf-8") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")
    first = result["first_bad"]
    detail = f"step {first['step']} {first['axis']} {first['value_rad']:.9g} rad" if first else "none"
    print(f"Raw targets outside {result['profile_id']}: {result['bad_steps']}/{result['steps']} steps, first {detail}")


if __name__ == "__main__":
    main()
