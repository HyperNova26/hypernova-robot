// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import {readFileSync} from "node:fs";
import test from "node:test";
import vm from "node:vm";

const src = readFileSync(new URL("../hn_gateway/static/app.js", import.meta.url), "utf8");
const identify = vm.runInNewContext(src.slice(src.indexOf("const measured ="), src.indexOf("const reason = (value)")) + "\nnavIdentity");
const event = {identity: ["goal-1", "run-1", 2], sim_time_s: 2.5, generation: 3, event: "aborted"};

test("live Nav2 history and printed report retain the original action failure and recovery advice", () => {
  for (const [code, reason] of [[102, "좌표 변환"], [103, "경로를 수정"], [105, "진행 부족"], [123, "주행 기록"]]) {
    const text = identify({...event, follow_path_error: code});
    assert.ok(text.includes("Nav2 " + code) && text.includes(reason) && text.includes("goal-1"));
  }
  assert.doesNotMatch(identify(event), /진행 부족|Nav2/);
});
