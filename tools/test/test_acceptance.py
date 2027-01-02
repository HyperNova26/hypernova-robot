# SPDX-License-Identifier: Apache-2.0
"""M27 negative controls. A known unsafe outcome is never a successful stop."""
import gzip
import json
from pathlib import Path
import subprocess

import pytest

from m27_sim.acceptance import matrix
from m27_sim.evidence import CASES, check_print_rows, crc_timeline, inspect_run, junit


@pytest.mark.parametrize("damage", ["누락", "순서", "중복", "값"])
def test_pdf_replays_every_printed_row_in_order(damage):
    rows = ["미점검 지점", "W2", "HOME", "요청 · 조기 귀환", "증거 aff0"]
    page = "미점검 지점\nW2\nHOME\n요청 조기 귀환\f증거 aﬀ0"
    check_print_rows(rows, page)
    broken = {"누락": page.replace("요청 조기 귀환", ""), "순서": page.replace("W2\nHOME", "HOME\nW2"),
              "중복": page.replace("HOME", "W2"), "값": page.replace("aﬀ0", "aﬀ1")}
    with pytest.raises(ValueError, match="PDF row"):
        check_print_rows(rows, broken[damage])


@pytest.mark.parametrize("params", [["--real"], ["--bench"], ["--driver", "0"], ["--driver", "65536"],
                                    ["--driver", "1234", "extra"], ["--replay", "only"]])
def test_refuse_unrecognized_entry_before_build(params):
    run = subprocess.run(["bash", str(Path(__file__).resolve().parents[1] / "m27_sim/verify_sim.sh"), *params],
                         capture_output=True, timeout=3)
    assert run.returncode == 2 and b"Usage" in run.stderr


@pytest.mark.parametrize("problem", ["skipped", "failure", "error", "duplicate", "omitted"])
def test_no_partial_xml_passes(tmp_path, problem):
    path = tmp_path/"suite.xml"
    case = '<testcase classname="x" name="test_f01">'
    node = f"<{problem}/>" if problem in ("skipped", "failure", "error") else ""
    n = 2 if problem in ("omitted", "duplicate") else 1
    row = (case+node+"</testcase>") * (2 if problem == "duplicate" else 1)
    path.write_text(f'<testsuites><testsuite tests="{n}" errors="0" skipped="0" failures="0">'
                    + row + "</testsuite></testsuites>")
    with pytest.raises(ValueError):
        junit(path)


@pytest.mark.parametrize("bad", ["run", "environment", "code", "map", "foreign", "receipt", "sample", "route"])
def test_refuse_cross_trial_join(bad, monkeypatch):
    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[2]/"ros_pkgs/hn_patrol"))
    from hn_patrol.queue import route_token

    key = "a"*32
    meta = dict(robot="HYPER-v1", code_sha256="known", mode="SIM", map_version="v3",
                firmware=None, control="example", joint_feedback=None)
    run = dict(provenance=meta, id=key, status="HELD", reason="STOP", route_id=1, item_id=1)
    segments = [dict(name="W1")]
    token = route_token(1, 1, "v3", segments, [[-48.46, 119.61]]*2)
    selected = dict(snapshot=True, route_id=1, item_id=1, token=token)
    item = dict(run=run, events=[dict(run_id=key, kind="SELECTED", detail=selected)], visits=[], charges=[],
                samples=[dict(run_id=key)], segments=segments, route_evidence="SNAPSHOT", missed=["W1"], revision=1)
    seen = set()
    assert inspect_run(item, "SIM", "known", seen, "v3")["id"] == key
    if bad != "run":
        seen.clear()
    if bad == "environment":
        meta["mode"] = "MOCK"
    if bad == "code":
        meta["code_sha256"] = "other"
    if bad == "map":
        meta["map_version"] = "v4"
    if bad == "foreign":
        item["visits"].append(dict(run_id="other"))
    if bad == "receipt":
        selected["route_id"] = 2
    if bad == "sample":
        item["samples"][0]["run_id"] = "other"
    if bad == "route":
        del item["segments"]
    with pytest.raises(ValueError):
        inspect_run(item, "SIM", "known", seen, "v3")


@pytest.mark.parametrize("bad", ["missing", "wrong"])
def test_no_case_substitution(bad):
    cases = {k+"/"+c: {} for k, vv in CASES.items() for c in vv}
    runs = dict.fromkeys([*cases, "mock/complete", "mock/stall"], [])
    cases.pop("m26/crc")
    if bad == "wrong":
        cases["m26/extra"] = {}
    with pytest.raises(ValueError, match="coverage"):
        matrix(dict(runs=runs, trials=cases))


@pytest.mark.parametrize("bad", ["post_tx", "confirmed", "stopped", "supported", "restart", "wrong_run"])
def test_crc_fault_is_not_a_supported_stop(tmp_path, bad):
    t = 1000000
    bus = [dict(op="send", tx={"11": "command"}, us=t+220),
           dict(op="reply", us=t+320, ok=False, confirmed=0, accepted=1, stop=12, brake_answered=0, answered=2047, failed_slot=11),
           dict(op="brake", tx={"11": "brake"}, us=t+570),
           dict(op="reply", ok=True, brake_answered=4095, us=t+890)]
    ticks = [dict(step=1, applied=[.3, 0, 0], physics=dict(fault="MOTOR_CRC"), intent=dict(run="run")),
             dict(step=2, applied=[0, 0, 0], physics=dict(seq=1, feedback_axes=0), stopped=False,
                  intent=dict(queue="HELD"))]
    proof = dict(stop_step=1, run_id="run", observer=dict(eligible=False, state="UNSAFE"),
                 metrics=dict(supported_stop=False, trunk_contact=True, first_ground_s=.8))

    def store():
        with gzip.open(tmp_path/"bus.jsonl.gz", "wt") as stream:
            stream.writelines(json.dumps(row)+"\n" for row in bus)
        (tmp_path/"ticks.jsonl").write_text("".join(json.dumps(row)+"\n" for row in ticks))

    store()
    assert crc_timeline(tmp_path, proof)["supported"] is False
    if bad == "post_tx":
        bus.append(dict(op="send", tx={"0": "command"}, us=t+1000))
    if bad == "confirmed":
        bus[1]["confirmed"] = 1
    if bad == "stopped":
        ticks[-1]["stopped"] = True
    if bad == "supported":
        proof["metrics"]["supported_stop"] = True
    if bad == "restart":
        proof["observer"]["eligible"] = True
    if bad == "wrong_run":
        proof["run_id"] = "other"
    store()
    with pytest.raises(ValueError):
        crc_timeline(tmp_path, proof)
