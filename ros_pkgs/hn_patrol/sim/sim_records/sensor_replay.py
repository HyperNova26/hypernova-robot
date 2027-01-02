# SPDX-License-Identifier: Apache-2.0
"""M25 offline replay. The estimator receives only the dock prior and measured inputs."""
import json
import math

from hn_patrol.perception import Perception
from hn_patrol.route import BODY_RADIUS
from sim_models.sensor_plant import SensorPlant, dock_prior


FAULT = {"patrol": "", "crossing": "OBSTACLE_BLOCKED", "scan": "SCAN_STALE",
         "localization": "LOCALIZATION_LOST", "frame": "INSPECTION_UNKNOWN"}


def check(ok, message):
    if not ok:
        raise ValueError(message)


def _vector(value):
    check(isinstance(value, list) and len(value) == 3
          and all(type(v) in (int, float) and math.isfinite(v) for v in value), "invalid vector")
    return value


def _motion(row, before, owners, attempt):
    """Check the application boundary, including the unscaled receiver sample."""
    applied, authorized = _vector(row["applied"]), _vector(row["authorized"])
    if not any(applied):
        return
    intent, gen = row["intent"], row["generation"]
    now, issued, expires = _vector(row["lease"])
    scale = before["speed_scale"]
    check(before["ready"] and not before["latched"] and not before["reason"] and 0 < scale <= 1.,
          "movement under sensor hold")
    check(applied == [v * scale for v in authorized]
          and math.hypot(*authorized[:2]) <= 1.000001 and abs(authorized[2]) <= 1.,
          "receiver velocity or attenuation mismatch")
    check(intent and intent["connected"] is True and intent["canceling"] is False
          and intent["phase"] == "NAV" and intent["queue"] == "ARMED"
          and intent["run"] and intent["attempt"] == attempt and intent["goal"]
          and intent["goal"] == intent["selected"], "movement without current goal")
    check(type(gen) is int and 0 < gen == intent["generation"] and 0 < issued <= now
          and now < min(intent["deadline_ms"], expires) and 0 < expires - issued <= 80,
          "expired or mismatched motion lease")
    identity = (intent["goal"], attempt)
    check(owners.setdefault(gen, identity) == identity, "generation reused for another goal")


def _resume(previous, row, estimator, t):
    old, new = previous["intent"], row["intent"]
    check(old and new and old["phase"] == old["queue"] == "HELD" and new["queue"] == "ARMED"
          and old["run"] and old["run"] == new["run"] and old["attempt"] == 1 and new["attempt"] == 2
          and new["connected"] and not new["canceling"]
          and estimator.resume(t, stopped=previous["stopped"]), "invalid crossing resume")


def replay(folder, campus, case):
    """Reconstruct each decision first, then compare with an independently stepped fixture."""
    check(case in FAULT, "unknown sensor case")
    estimator = Perception(campus, dock_prior(campus))
    plant = SensorPlant(campus, case)
    last_xy, estimate = campus.station, dock_prior(campus)
    previous = run_id = fault_step = resume_step = None
    owners, fault = {}, ""
    last_gen = last_now = held_gen = steps = scans = moving = slowed = corrections = 0
    distance = sum_sq = max_error = max_yaw = max_odom = 0.
    min_gap = None
    with (folder / "ticks.jsonl").open(encoding="utf8") as stream:
        for steps, line in enumerate(stream, 1):
            row = json.loads(line)
            check(type(row["step"]) is int and row["step"] == steps, "missing or reordered step")
            t, intent = steps / 50, row["intent"]
            if intent is not None:
                now, _, _ = _vector(row["lease"])
                check(now > last_now and intent["generation"] >= last_gen, "clock or generation rollback")
                last_now, last_gen = now, intent["generation"]
                if intent["run"]:
                    run_id = run_id or intent["run"]
                    check(run_id == intent["run"], "run changed")
            else:
                check(not last_now, "driver disappeared")

            # The operator can only release a previously observed hold between
            # frames. HTTP/report validation independently checks the request.
            if previous and previous["sensors"]["latched"] and not row["before"]["reason"]:
                check(case == "crossing" and not resume_step, "unexpected automatic release")
                _resume(previous, row, estimator, (steps-1)/50)
                resume_step = steps
            before = estimator.status(t)
            check(before == row["before"], "pre-integration decision mismatch")
            _motion(row, before, owners, 2 if resume_step else 1)
            if any(row["applied"]):
                check(not fault or resume_step, "motion after fault")
                check(not resume_step or row["generation"] > held_gen, "retired generation moved")
                moving += 1
                slowed += int(before["speed_scale"] < 1.)

            # Neither the actor nor the physics pose is an estimator input.
            twist, scan = _vector(row["twist"]), row["scan"]
            pose = estimator.measure(t, twist, scan)
            after = estimator.status(t)
            check(pose == _vector(row["estimated"]) and after == row["sensors"],
                  "measurement replay mismatch")
            measured, rays = plant.advance(steps, row["applied"])
            check(list(measured) == twist and (None if rays is None else rays.tolist()) == scan,
                  "sensor fixture mismatch")
            truth = plant.pose.tolist()
            check(truth == _vector(row["truth"]) and
                  (None if plant.actor is None else plant.actor.tolist()) == row["pedestrian"],
                  "physics or actor mismatch")
            xy = truth[:2]
            check(campus.free(*xy) and campus._clear(last_xy, xy)
                  and campus.free(*pose[:2]) and campus._clear(estimate[:2], pose[:2]), "map exclusion crossed")
            if plant.actor is not None:
                gap = math.dist(xy, plant.actor) - BODY_RADIUS - .22
                min_gap = gap if min_gap is None else min(gap, min_gap)
                check(gap >= .10, "insufficient pedestrian clearance")

            distance += math.dist(xy, last_xy)
            error = math.dist(pose[:2], xy)
            sum_sq += error**2
            max_error = max(max_error, error)
            max_yaw = max(max_yaw, abs(math.remainder(pose[2] - truth[2], math.tau)))
            if after["mode"] == "ODOMETRY":
                max_odom = max(max_odom, t - estimator.localizer.fix)
            if scan is not None:
                scans += 1
                if after["mode"] == "TRACKING":
                    vx, vy, wz = twist
                    x, y, yaw = estimate
                    c, s = math.cos(yaw), math.sin(yaw)
                    prediction = [x + (vx*c-vy*s)/50, y + (vx*s+vy*c)/50, yaw + wz/50]
                    corrections += int(math.dist(prediction, pose) > 1e-8)

            # A fault found by this observation suppresses the NEXT interval.
            if after["latched"]:
                check(after["reason"] == FAULT[case] and not resume_step, "unexpected sensor fault")
                if not fault:
                    fault, fault_step, held_gen = after["reason"], steps, last_gen
            if case == "frame" and intent and intent["run"] and intent["phase"] == "HELD" and not fault:
                check(previous["intent"]["phase"] == "INSPECT" and not any(row["applied"]),
                      "missing frame outside inspection")
                fault, fault_step = FAULT[case], steps
            previous, estimate, last_xy = row, pose, xy

    check(steps and moving and run_id and not any(previous["applied"]) and previous["stopped"] is True,
          "incomplete trial or unconfirmed endpoint")
    rms = math.sqrt(sum_sq / steps)
    endpoint = math.dist(last_xy, campus.station)
    check(corrections and rms <= .10 and max_error <= .15 and max_yaw <= .08, "localization bounds")
    check(fault == FAULT[case], "expected fault missing")
    if case == "crossing":
        check(slowed and min_gap is not None and resume_step
              and any(a == 2 for _, a in owners.values()), "incomplete crossing response")
    if case in ("patrol", "crossing"):
        check(endpoint <= .20, "outside dock")
    else:
        check(previous["intent"]["phase"] == "HELD" and fault_step < steps, "missing terminal hold")
    return dict(case=case, steps=steps, scans=scans, distance_m=distance, endpoint_m=endpoint,
                rms_position_m=rms, max_position_m=max_error, max_yaw_rad=max_yaw, max_odometry_s=max_odom,
                corrections=corrections, min_gap_m=min_gap, moving_steps=moving, slowed_steps=slowed,
                fault=fault, fault_step=fault_step, resume_step=resume_step, run_id=run_id,
                generations=[[g, goal, a] for g, (goal, a) in owners.items()], hardware_approved=False)
