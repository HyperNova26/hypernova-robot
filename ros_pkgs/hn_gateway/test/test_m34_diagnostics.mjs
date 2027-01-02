// SPDX-License-Identifier: Apache-2.0
// Exercise the live status strip and the event formatter shared by history and print.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const asset = (name) => readFileSync(new URL("../hn_gateway/static/" + name, import.meta.url), "utf8");
const source = asset("app.js");
const extract = (from, to) => source.slice(source.indexOf(from), source.indexOf(to));
const nodes = new Map([...asset("index.html").matchAll(/id="([^"]+)"/g)].map(x => [x[1], {}]));
const display = vm.runInNewContext(
  extract("const supportedStance =", "function renderNav(") +
  extract("function brief(", "const systemRun =") + "({ renderPhysics, brief })", {
    $: id => nodes.get(id), text: (id, value) => { nodes.get(id).text = value; },
    measured: String, count: String, systemSim: () => true,
  });
const fault = { simulation_only: true, feedback_axes: 0, fault: "MOTOR_CRC", terminal: true, stopped: false };
const observer = { source: "SIM_OBSERVER", restart_allowed: false, state: "UNSAFE", brake_axes: 12 };
const evidence = { run_id: "one", board: "R7", last_valid_ms: 5620, simulation_only: true,
  restart_allowed: false, hardware_support: "UNKNOWN", source: "SIM_BOARD",
  fault: "MOTOR_CRC", support: "UNSAFE", axes: ["RR_calf"], silent_legs: [], brake_axes: 12 };
const summary = (detail, run_id = "one") => display.brief({ run_id, kind: "BOARD_DIAGNOSTIC", detail });

test("all brakes acknowledged does not imply support or restart", () => {
  display.renderPhysics(fault, observer, evidence);
  const line = nodes.get("physics-diagnostic");
  assert.equal(line.hidden, false);
  assert.equal(line.text, summary(evidence));
  assert.match(line.text, /RR_calf.*제동 응답 12\/12축.*모의 지지 실패.*접촉은 SIM 전용.*실물 지지 미확인.*재출발 금지/);
  display.renderPhysics(undefined, undefined, undefined);
  assert.ok(line.hidden && !line.text);
});

test("CAN outage suppresses stale responses and keeps last valid acquisition time", () => {
  const lost = { ...evidence, source: "CAN_LOST" };
  display.renderPhysics(fault, observer, lost);
  assert.match(nodes.get("physics-diagnostic").text, /CAN 단절.*마지막 정상 IF-12 5620 ms.*미확인/);
  assert.doesNotMatch(summary(lost), /12\/12|RR_calf|모의 지지 실패/);
  assert.ok(nodes.get("physics-brake").hidden);
  assert.equal(nodes.get("physics-seq").text, "미확인");
  assert.match(nodes.get("physics-axes").text, /미확인/);
});

test("an offline log comparison never restores movement", () => {
  const s = summary({ ...evidence, source: "RECONCILED_LOG", fault: "CAN_BUS_OFF",
    local_support_rounds: 250, axes: [], brake_axes: 0, support: "SUPPORTED" });
  assert.match(s, /복구 후 보드 기록 대조.*제동 미요청.*로컬 지지 250주기.*모의 지지 확인.*재출발 금지/);
});

test("a failed CAN takeover and an implausible measurement show actual brake evidence", () => {
  const lost = { ...evidence, source: "RECONCILED_LOG", fault: "CAN_BUS_OFF", catch_requested: true,
    joint_motion: "INHIBITED", local_support_rounds: 0, axes: [] };
  assert.match(summary(lost), /CAN 단절.*제동 응답 12\/12축.*보조 지지 요청.*재출발 금지/);
  assert.doesNotMatch(summary(lost), /제동 미요청/);
  assert.match(summary({ ...evidence, fault: "MOTOR_RANGE", catch_requested: true }),
    /관절 측정 범위 이탈.*RR_calf.*체결 미확인/);
});

test("local joint quiet and a secondary catch request do not certify support", () => {
  const hold = { ...evidence, fault: "POLICY_REFUSED", joint_motion: "QUIET", axes: [],
    brake_axes: 0, support: "PENDING", catch_requested: false };
  display.renderPhysics(fault, { ...observer, brake_axes: 0, state: "PENDING" }, hold);
  assert.ok(nodes.get("physics-brake").hidden);
  assert.match(summary(hold), /관절 속도 기준 충족.*제동 미요청.*지지 관측 중.*재출발 금지/);
  assert.match(summary({ ...hold, joint_motion: "INHIBITED", catch_requested: true, local_fault_axes: ["RR_calf"] }),
    /자세 제어 중단.*추가 오류 RR_calf.*체결 미확인.*실물 지지 미확인/);
});

test("silent-leg diagnosis is explicit, foreign or permissive evidence is rejected", () => {
  const leg = { ...evidence, fault: "BRAKE_TIMEOUT", silent_legs: ["FL"], brake_axes: 9,
    axes: ["FL_hip", "FL_thigh", "FL_calf"] };
  assert.match(summary(leg), /FL_hip.*FL_thigh.*FL_calf.*다리 전체 무응답 FL.*9\/12축/);
  assert.match(summary(leg, "other"), /실행 불일치/);
  assert.match(summary({ ...leg, restart_allowed: true }), /진단 무효/);
});
