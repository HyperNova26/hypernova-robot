#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""M27.1 campus fault experiments. Reuse the pre-fault M26 control inputs only."""
import argparse
from dataclasses import asdict, dataclass
from hashlib import sha256
from itertools import product
import json
from pathlib import Path

import numpy as np

from gait_assets import SCENE
from integrated_plant import source
from m6_sim import power
from m23_audit import metrics
from m23_loop import bridge
from m23_trial import BOARDS, dump, load, sha
from m23_wire_audit import audit
from m23_world import PERIOD, START, STEP, require
from m231_stop import Scenario, observer_input
from m26_loop import Drive, ZERO
from m271_support import Catch, audit_catch


@dataclass(frozen=True)
class Trial:
    fault: str
    catch: Catch | None = Catch()
    offset: int = 0
    load: float = 0.
    reverse: bool = False


# Same trajectory until the fault for both board profiles. The first two
# controls have no additional mechanism. Degraded designs must stay visible.
CONTROLS = {
    "brake_only": Trial("crc", None),
    "rail_only": Trial("rail", None),
    "weak": Trial("crc", Catch(cap=2.)),
    "missing_calf": Trial("crc", Catch(axes=0x7ff)),
    "late": Trial("rail", Catch(delay_us=70000)),
}
CASES = dict(CONTROLS, disconnect=Trial("disconnect"), estop=Trial("estop"))
for cause, kg, reverse, shift in product(("crc", "rail"), (0, 1), (False, True), (0, 4, 8, 12)):
    name = f"{cause}_{kg}kg_{'rev' if reverse else 'fwd'}_{shift*20}ms"
    CASES[name] = Trial(cause, offset=shift, load=float(kg), reverse=reverse)


class FaultDrive(Drive):
    def __init__(self, root, data, call, spec, step):
        super().__init__(root, data/SCENE, (-48.46, 119.61), call, catch=spec.catch, load=spec.load)
        self.spec = spec
        self.trigger = START + (step + spec.offset - 1) * PERIOD

    def _motor_fault(self, now):
        return self.spec.fault if now == self.trigger else ""

    def remove_power(self):
        # NC2 interrupts the MCU. NC1 opens the independent contactor. Even
        # releasing NC2 later cannot supply new targets or simulated feedback.
        now, w = self.now, self.world
        self.session.revoke()
        result = self.call("interlock", now)
        require(result["ok"] and result["stop"] == 2, "loss of interlock")
        self.halt = dict(us=now, reason=self.spec.fault, **result)
        self.event, self.fault, self.quiet = now, "POWER_LOSS", 0
        delay = 0
        if self.spec.fault == "estop":
            log = power.audit(power.trace(power.TestLoad()))
            require(log["verdict"] == "SIM_CUTOFF_CONFIRMED", "independent cutoff missing")
            delay = log["observed"]["open_ms"]*1000
            self.release = now + log["observed"]["release_ms"]*1000
        # Observe the full interval between the NC2 trip and NC1 opening.
        # Advancing the plant outside Drive.step would lose 16 samples here.
        require(delay in (0, PERIOD), "unexpected power timeline")
        if delay:
            self.step(ZERO, 0, True, 40, 1.)
        w.disconnect_power(now + delay)
        if self.spec.catch:
            w.trip(w.off_us)

    def simulate(self, prefix):
        for index in range(len(prefix)+self.spec.offset):
            row = prefix[min(index, len(prefix)-1)]
            cmd = tuple(row["applied"])
            if self.spec.reverse and any(cmd):
                cmd = (-abs(cmd[0]), 0., 0.)
            if self.now == self.trigger and self.spec.fault in ("rail", "estop"):
                self.remove_power()
                break
            self.step(cmd, row["generation"], row["terminal"], row["ttl_ms"], row["before"]["speed_scale"])
        require(self.halt and self.event == self.trigger and self.first is not None and not self.session.bound,
                "fault not reached during walking")
        while self.now < self.event + 5_000_000:
            if self.spec.fault == "estop" and self.now == self.release:
                require(self.call("release", self.now)["ok"], "interlock release missing")
            self.step(ZERO, 0, True, 40, 1.)
            require(self.command == ZERO and not self.still, "motion authorization after fault")
        require(self.call("tick", self.now)["ok"], "incomplete controller window")


def fingerprint(trace):
    digest = sha256()
    for key, value in sorted(trace.items()):
        digest.update(str((key, value.shape, value.dtype)).encode())
        digest.update(value.tobytes())
    return digest.hexdigest()


def assess(drive, rows, board):
    spec, halt = drive.spec, drive.halt
    trace = drive.world.trace()
    stats = metrics(trace, drive.event, drive.world.targets)
    wire = audit(rows, board, spec.fault)
    off = drive.world.off_us
    stop, brake_axes = {"rail": (2, 0), "estop": (2, 0), "crc": (12, 12), "disconnect": (7, 11)}[spec.fault]
    require(halt["stop"] == stop and halt["brake_answered"].bit_count() == brake_axes and
            rows[-1]["confirmed"] == (drive.event-START)//PERIOD and
            rows[-1]["accepted"] == rows[-1]["confirmed"] + int(off is None) and
            wire["go_brake"] == (12 if off is None else 0), "bad fault sequence")
    if off is not None:
        require(not trace["tau"][trace["us"] > off].any() and
                not (trace["deliveries"]["us"] >= off).any(), "motor energy or communication after cutoff")
        require(sum(r["op"] == "release" for r in rows) == int(spec.fault == "estop"), "NC2 release")
    if spec.fault == "disconnect":
        require(rows[-1]["brake_failed"] == 0x800 and rows[-1]["brake_answered"] == 0x7ff,
                "missing axis was credited")
    catch = audit_catch(trace, off if off is not None else halt["us"], spec.catch) if spec.catch else None
    outcome = drive.call("assess", drive.now, observer_input(trace, drive.event, halt, Scenario()))
    rows.pop()  # assessment stream is derived from the physical trace
    safe = stats["supported_stop"]
    require(outcome["ok"] and outcome["fault_latched"] and
            not any(outcome[k] for k in ("eligible", "automatic", "repeat", "early", "old", "rebound")) and
            outcome["state"] == drive.stop_observation()["state"] and
            (outcome["state"] == "SUPPORTED") == safe, "observer or recovery mismatch")
    if safe:
        require(outcome["samples"] == 4001 and outcome["confirmed_us"] >= drive.event + 400*STEP,
                "incomplete support window")
    return dict(spec=asdict(spec), stop_us=drive.event, halt=halt, power_off_us=off,
                wire=wire, observer=outcome, metrics=stats, catch=catch,
                physics_sha256=fingerprint(trace),
                bus_sha256=sha256(json.dumps(rows, allow_nan=False, sort_keys=True).encode()).hexdigest())


def check_batch(batch):
    require(set(batch) == set(BOARDS), "missing board")
    for board, cases in batch.items():
        require(set(cases) == set(CASES), "incomplete fault suite")
        for name, result in cases.items():
            require(result["spec"] == asdict(CASES[name]), "wrong configuration")
            require(result["physics_sha256"] == batch["R7"][name]["physics_sha256"], "board physics differ")
            require(result["observer"]["state"] == ("UNSAFE" if name in CONTROLS else "SUPPORTED"),
                    f"unexpected response: {board} {name}")
            if name in ("brake_only", "rail_only"):
                require(result["metrics"]["trunk_contact"], "baseline failure missing")
            if name == "weak":
                require(result["catch"]["saturated_steps"] > 0, "no saturation")
        require(cases["brake_only"]["bus_sha256"] == cases["crc_0kg_fwd_0ms"]["bus_sha256"] and
                cases["rail_only"]["bus_sha256"] == cases["rail_0kg_fwd_0ms"]["bus_sha256"],
                "catch changed traffic or required new motion")


def run(args):
    folder = args.root / "crc"
    trial = load(folder/"audit.json")
    require(trial["simulation_only"] and trial["case"] == "crc" and trial["fault"] == "MOTOR_CRC"
            and trial["observer"]["state"] == "UNSAFE" and not trial["hardware_approved"],
            "expected the unmodified unsupported campus CRC control")
    require(load(folder/"source.json") == source(args.root, args.data), "wrong assets")
    records = [json.loads(line) for line in (folder/"ticks.jsonl").read_text().splitlines()]
    prefix = records[:trial["stop_step"]]
    require(prefix[-1]["physics"]["fault"] == "MOTOR_CRC" and
            prefix[-1]["intent"]["run"] == trial["run_id"] and all(
                r["step"] == i and not r["terminal"] for i, r in enumerate(prefix, 1)), "wrong source run")
    results = {}
    for board in BOARDS:
        results[board] = {}
        for name, spec in CASES.items():
            rows = []
            with bridge(args.bridge, board, rows) as call:
                drive = FaultDrive(args.root, args.data, call, spec, len(prefix))
                drive.simulate(prefix)
                result = assess(drive, rows, board)
                if name == "brake_only":
                    with np.load(folder/"physics.npz", allow_pickle=False) as original:
                        require(result["physics_sha256"] == fingerprint(original), "baseline does not match campus")
                results[board][name] = result
                print(board, name, result["observer"]["state"], "latched", flush=True)
    check_batch(results)
    summary = dict(simulation_only=True, hardware_approved=False, physical_stop_approved=False,
                   policy_approved=False, robots=1, source_run=trial["run_id"], source_sha256=sha(folder/"ticks.jsonl"),
                   results=results)
    if args.replay:
        require(load(args.output) == summary, "build or replay divergence")
    else:
        require(not args.output.exists(), "refuse to overwrite evidence")
        dump(args.output, summary)
    print("M27.1 verified", len(BOARDS)*len(CASES), "fault trials, including unsafe controls. REAL NOT_RUN")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--root", type=Path, required=True)
    cli.add_argument("--bridge", type=Path, required=True)
    cli.add_argument("--data", type=Path, default=Path.home()/"hypernova-data")
    cli.add_argument("--output", type=Path, required=True)
    cli.add_argument("--replay", action="store_true")
    run(cli.parse_args())
