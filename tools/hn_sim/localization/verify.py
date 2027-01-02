#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Offline F16 experiment. A unique grid hypothesis is never a localization fix or motion permit."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[3]
TRIALS = ROOT/"ros_pkgs/hn_patrol/sim"
sys.path[:0] = [str(TRIALS.parent), str(TRIALS)]
if __name__ == "__main__":
    # Restrict only this standalone process. Do not change the caller's affinity on import.
    if hasattr(os, "sched_getaffinity"):
        os.sched_setaffinity(0, {max(os.sched_getaffinity(0))})
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS",
                "BLIS_NUM_THREADS", "VECLIB_MAXIMUM_THREADS"):
        os.environ[key] = "1"

import numpy as np

from campus_runtime import CampusInputs, SOURCE
from hn_patrol.localization import ANGLES, MOUNT_X, RANGE_M
from sim_models.sensor_plant import SensorPlant

RAYS = np.arange(.01, RANGE_M, .015)  # Match the M25 range sampler, in metres.
TOLERANCE_M = .025
MIN_HITS = 8


class GridSearch:
    """Full campus search at cell centres. Input is a single scan and an independent heading."""

    def __init__(self, campus):
        self.campus = campus
        v, u = np.nonzero(campus._safe[::-1])
        self.uv = np.column_stack((u, v))
        # Only mapped walls reflect. Keepout and terrain layers restrict the
        # set of possible centres but must not generate fictional reflectors.
        pad = math.ceil((RANGE_M+MOUNT_X)/campus.resolution)+2
        walls = np.pad((campus._grid < 90)[::-1], pad)
        self.walls, self.width = walls.ravel(), walls.shape[1]
        self.centres = ((v+pad)*self.width+u+pad).astype(np.int32)

    def xy(self, index):
        return (self.campus.origin[:2]+(self.uv[index]+.5)*self.campus.resolution).tolist()

    def search(self, scan, heading):
        result = dict(decision="HOLD", motion_authorized=False, candidate=None,
                      searched_centres=0, full_matches=None)
        if type(heading) not in (float, int) or not math.isfinite(heading):
            return dict(result, reason="INDEPENDENT_HEADING_REQUIRED")
        r = np.asarray(scan)
        if (r.shape != ANGLES.shape or r.dtype.kind not in "iuf" or not np.isfinite(r).all()
                or np.any((r <= 0) | (r > RANGE_M))):
            return dict(result, reason="INVALID_SCAN")
        hits = np.flatnonzero(r < RANGE_M)
        result["returns"] = len(hits)
        if len(hits) < MIN_HITS:
            return dict(result, reason="INSUFFICIENT_RETURNS")

        # Translation invariance at cell centres allows every location to use
        # the same ray offsets. Avoid unstable roundoff at exact grid edges.
        def cells(fn):
            offsets = MOUNT_X*fn(heading)+RAYS[:, None]*fn(heading+ANGLES)
            return .5+offsets/self.campus.resolution
        dx, dy = cells(np.cos), cells(np.sin)
        if any(np.min(np.abs(a-np.rint(a))) < 1e-10 for a in (dx, dy)):
            return dict(result, reason="GRID_BOUNDARY_TIE")
        shift = (np.floor(dx)+self.width*np.floor(dy)).astype(np.int32)
        ids = np.arange(len(self.centres))
        result["searched_centres"] = len(ids)
        # A first hit anywhere in the tolerance band is necessary. This
        # prefilter may retain occluded walls, so it can never award a match.
        for i in hits[np.argsort(r[hits])]:
            offsets = np.unique(shift[np.abs(RAYS-r[i]) <= TOLERANCE_M, i])
            valid = self.walls[self.centres[ids, None] + offsets].any(axis=1)
            ids = ids[valid]
            if len(ids) < 16:
                break
        result["after_prefilter"] = len(ids)
        # Check *all* surviving hypotheses with all beams, including missing
        # returns and any closer wall visible before the supposed endpoint.
        matches = []
        for start in range(0, len(ids), 32):
            batch = ids[start:start+32]
            walls = self.walls[self.centres[batch, None, None] + shift]
            first = np.where(walls.any(axis=1), RAYS[walls.argmax(axis=1)], RANGE_M)
            consistent = ((first < RANGE_M) == (r < RANGE_M)) & (np.abs(first-r) <= TOLERANCE_M)
            matches.extend(batch[consistent.all(axis=1)].tolist())
        result["full_matches"] = len(matches)
        if not matches:
            return dict(result, reason="MAP_MISMATCH")
        if len(matches) > 1:
            a = self.xy(matches[0])
            b = max((self.xy(i) for i in matches), key=lambda x: math.dist(a, x))
            return dict(result, reason="AMBIGUOUS", examples=[a, b], separation_m=math.dist(a, b))
        return dict(result, reason="UNIQUE_ON_GRID", candidate=self.xy(matches[0]))


def experiment(campus):
    search = GridSearch(campus)
    rows = []

    def test(name, xy, yaw, expected, *, seed=34, observed_heading=True, corrupt=None):
        sim = SensorPlant(campus, "reference", seed=seed)
        assert campus.free(*xy)
        sim.pose[:] = (*xy, yaw)
        scan = sim._scan(0.)
        if corrupt == "encoder":
            scan = np.roll(scan, len(ANGLES)//2)
        if corrupt == "missing":
            scan = scan[:-1]
        heading = yaw if observed_heading else None
        result = search.search(scan, heading)
        # Only this evaluator knows the true XY. Uncertainty is not success.
        assert result["decision"] == "HOLD" and not result["motion_authorized"]
        assert result["reason"] == expected, (name, result)
        if result["candidate"] is not None:
            error = math.dist(result["candidate"], xy)
            assert expected == "UNIQUE_ON_GRID" and error < 1e-8 and result["full_matches"] == 1
            result["centre_error_m"] = error
        else:
            assert expected != "UNIQUE_ON_GRID"
        if expected == "AMBIGUOUS":
            assert result["full_matches"] >= 2 and result["separation_m"] > 4.
        rows.append(dict(case=name, truth_xy_m=xy, independent_heading_rad=heading, seed=seed,
                         scan_m=scan.tolist(), **result))

    test("near_station", [-48.5, 119.6], .391, "UNIQUE_ON_GRID")
    test("north", [-13.4, 157.3], -1.173, "UNIQUE_ON_GRID")
    test("south", [-8.3, 84.8], 2.217, "UNIQUE_ON_GRID")
    test("repeated_geometry", [-16.3, 177.9], .391, "AMBIGUOUS")
    test("open_demo_goal", [21.9, 184.4], .391, "INSUFFICIENT_RETURNS")
    test("actual_station_off_grid", campus.station, .391, "MAP_MISMATCH")
    test("encoder_shift", [-13.4, 157.3], -1.173, "MAP_MISMATCH", corrupt="encoder")
    test("missing_beam", [-8.3, 84.8], 2.217, "INVALID_SCAN", corrupt="missing")
    test("unknown_heading", [-48.5, 119.6], .391, "INDEPENDENT_HEADING_REQUIRED", observed_heading=False)
    test("sampling_boundary", [-48.5, 119.6], 0., "GRID_BOUNDARY_TIE")
    return dict(experiment="F16 offline grid search", checks_passed=True, acceptance_granted=False,
                simulation_only=True, hardware_approved=False, motion_authorized=False,
                map_version=campus.version, source_commit=SOURCE, frame="pair360_map",
                resolution_m=campus.resolution, safe_centres=len(search.centres),
                model="M25 static wall scan with exact independently supplied heading; cell centres only",
                beams=len(ANGLES), range_m=RANGE_M, minimum_returns=MIN_HITS, tolerance_m=TOLERANCE_M,
                cases=rows, credit="PAIR360 (Kim et al., IEEE RA-L 2024, ODbL 1.0) + HyperNova 2026-11-15")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--data", type=Path, default=Path(os.environ.get("HN_DATA_DIR", "~/hypernova-data")))
    cli.add_argument("--output", type=Path, required=True)
    args = cli.parse_args()
    if not __debug__:
        cli.error("assertions required")
    data = args.data.expanduser()
    with tempfile.TemporaryDirectory(prefix="hn-m34-location-") as tmp:
        inputs = CampusInputs.prepare(data/"nav2_v3",
                                      data/"pair360_map_v3/derived/nav2_sim_nogo/sim_nogo.yaml", Path(tmp))
        result = experiment(inputs.campus)
    files = (Path(__file__).resolve(), TRIALS/"campus_runtime.py", TRIALS/"sim_models/sensor_plant.py",
             TRIALS.parent/"hn_patrol/localization.py", TRIALS.parent/"hn_patrol/route.py")
    result["sources"] = {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False)+"\n")
    print("M34 F16 experiment", result["safe_centres"], "centres. Motion and acceptance withheld.")
    for row in result["cases"]:
        print(row["case"], row["reason"], row["full_matches"])


if __name__ == "__main__":
    main()
