#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Pin the original mission code and acceptance rules. Use the current sanitized bridge.
set -eo pipefail
[[ $# == 5 ]] || exit 2
root=$(git -C "$(dirname "$0")" rev-parse --show-toplevel)
prior=$(mktemp -d "${TMPDIR:-/tmp}/hn-m34-history.XXXXXXXX")
git -C "$root" archive a55b9b59ec5b6a821b1aed5e0bcbae1db8a1068e \
    tools/m27_sim tools/m6_sim policies/hyper/joint_limits_v0.1.json \
    ros_pkgs/hn_patrol/hn_patrol docs/architecture/patrol-acceptance.md | tar -x -C "$prior"
PYTHONPATH="$prior/ros_pkgs/hn_patrol:$PYTHONPATH" python3 -B "$prior/tools/m27_sim/acceptance.py" "$1/evidence" \
    --work "$2" --data "$3" --bridge "$4" --output "$5"
cmp "$1/acceptance.json" "$5/acceptance.json"
