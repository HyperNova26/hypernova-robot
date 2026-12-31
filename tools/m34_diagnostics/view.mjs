// SPDX-License-Identifier: Apache-2.0
// Offline, read-only companion to replay.py. No server or remote assets.
import assert from "node:assert/strict";
import { readFileSync, writeFileSync } from "node:fs";
import { join } from "node:path";
import vm from "node:vm";

const [folder] = process.argv.slice(2);
assert.ok(folder, "Usage: node tools/m34_diagnostics/view.mjs OUTPUT_DIR");
const raw = JSON.parse(readFileSync(join(folder, "diagnostics.json"), "utf8"));
assert.ok(raw.simulation_only && raw.diagnostic_check_passed && raw.restart_allowed === false &&
  raw.hardware_approved === false && raw.physical_stop_approved === false && raw.real_trials === 0);
const source = readFileSync(new URL("../../ros_pkgs/hn_gateway/hn_gateway/static/app.js", import.meta.url), "utf8");
const code = source.slice(source.indexOf("function diagnosticText("), source.indexOf("function renderPhysics("));
const format = vm.runInNewContext(code + "\ndiagnosticText");
const esc = value => String(value).replaceAll("&", "&amp;").replaceAll("<", "&lt;").replaceAll(">", "&gt;");
const all = [raw.crc, ...raw.runs];
assert.equal(new Set(all.map(r => r.run_id)).size, 113);
for (const run of all) {
  const [start, end] = run.events;
  assert.equal(run.events.length, 2);
  assert.ok(start.observed_us < end.observed_us && start.last_valid_ms === end.last_valid_ms);
  assert.ok(run.events.every(e => e.run_id === run.run_id && e.simulation_only && !e.restart_allowed &&
    e.hardware_support === "UNKNOWN" && e.board === start.board && !format(e).includes("진단 무효")));
  if (start.source === "CAN_LOST") {
    assert.equal(start.support, "UNKNOWN");
    assert.equal(start.brake_axes, null);
    assert.equal(end.source, "RECONCILED_LOG");
  }
}
const lost = raw.runs.filter(r => r.events[0].source === "CAN_LOST");
const partial = raw.runs.filter(r => r.events[0].source === "SIM_BOARD");
assert.equal(lost.length, 32);
assert.equal(partial.length, 80);
assert.equal(partial.filter(r => r.events[1].support === "UNSAFE").length, 40);

function timeline(run) {
  return run.events.map(e => `<div class="step"><time>${(e.observed_us / 1000).toFixed(2)} ms</time>
    <span>${esc(format(e))}</span></div>`).join("");
}
function entry(run) {
  const end = run.events[1], unsafe = end.support === "UNSAFE";
  const kind = end.source === "RECONCILED_LOG" ? "CAN 단절" :
    end.silent_legs.length ? "다리 전체 무응답" : end.fault === "MOTOR_ERROR" ? "모터 오류" : "축 무응답";
  return `<details><summary><strong>${esc(end.board)} · ${kind}</strong>
    <span>${esc(end.axes.join(", ") || "로컬 지지 제어")}</span>
    <span>${end.passive_model ? "가상 지지 장치 적용" : "추가 지지 장치 없음"}</span>
    <b class="${unsafe ? "fail" : "ok"}">${unsafe ? "모의 지지 실패" : "모의 지지 확인"}</b>
    <code>${esc(run.run_id)}</code></summary>${timeline(run)}</details>`;
}
const html = `<!doctype html>
<html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'unsafe-inline'">
<title>HYPER · 고장과 제동 기록</title>
<style>
*{box-sizing:border-box}body{margin:0;background:#f2f6f7;color:#16373e;font:15px/1.65 system-ui,sans-serif}
header{background:#102f36;color:white;padding:24px max(5vw,calc((100vw - 1040px)/2))}
h1{font-size:clamp(23px,4vw,32px);margin:6px 0}h2{margin:1.75em 0 .25em;font-size:21px}
p{margin:.4em 0 1em}header small{color:#8ce7d5;letter-spacing:.1em}
main{width:min(90%,1040px);margin:auto;padding-bottom:70px}code{font:13px/1.6 monospace;overflow-wrap:anywhere}
nav{display:flex;flex-wrap:wrap;gap:20px;padding:14px 0;border-bottom:1px solid #ccd8da}
a{color:#056f63;text-underline-offset:4px}section,details{background:white;border:1px solid #d5dfe0;border-radius:7px;margin:7px 0}
section{padding:14px 18px}.step,summary{display:grid;gap:4px 18px;align-items:center;padding:12px 16px}
.step{grid-template-columns:116px 1fr;border-top:1px solid #e5eded}time{font-variant-numeric:tabular-nums;color:#46646c}
summary{grid-template-columns:1fr 1.4fr 1fr auto;cursor:pointer}summary:hover{background:#f2fbf8}
summary code{grid-column:1/-1;color:#526d74}summary strong:before{content:"＋ ";color:#007b6c}
details[open] strong:before{content:"− "}.fail{color:#a23824}.ok{color:#006859}
@media(max-width:700px){summary,.step{grid-template-columns:1fr}.step{font-size:14px}}
</style>
<header><small>HYPER / M34 · SIM 기록 전용</small><h1>고장과 제동 기록</h1>
한 대의 기체 · 실물 시험 0건 · 모든 고장 후 재출발 금지</header>
<main><nav><a href="#crc">순찰 중 CRC 오류</a><a href="#can">CAN 단절 32건</a>
<a href="#partial">부분 고장 80건</a><a href="diagnostics.json">원본 진단 JSON</a></nav>
<h2 id="crc">순찰 중 12축이 제동에 응답했지만 기체 지지에 실패했다</h2>
<p>가상 보드 시각 기준이다. 발 접지와 몸통 접촉은 시뮬레이터에서만 확인했다. 실물의 지지 여부는 미확인이다.</p>
<section><strong>R7 · 실행 ID</strong>　<code>${esc(raw.crc.run_id)}</code>
<p>${raw.crc.live_history_verified ? "관제 화면에 전달한 값과 실행 보고서, 저장한 사건 이력을 대조했다." :
  "기존 M32 기록의 진단을 복원했다. 당시 관제에는 이 진단이 저장되지 않았다."}</p>
${timeline(raw.crc)}</section>
<h2 id="can">CAN 단절과 기록 복구 · 32건</h2>
<p>단절 중에는 마지막 유효 관측 시각만 남는다. 가상 MCU가 별도로 남긴 기록을 사후 대조했다.
행을 열면 시각별 판정을 볼 수 있다. 아래 M31 기록의 식별자는 개별 보드 시험에 부여했다.</p>
${lost.map(entry).join("")}
<h2 id="partial">부분 고장 · 80건 중 모의 지지 실패 40건</h2>
<p>같은 고장을 추가 지지 장치의 유무에 따라 비교했다. 가상 장치의 성능은 실물에 적용하기 전 별도 검증이 필요하다.</p>
${partial.map(entry).join("")}</main></html>`;
writeFileSync(join(folder, "diagnostics.html"), html);
console.log("PASS M34 offline board viewer, 113 SIM histories and 226 observations");
