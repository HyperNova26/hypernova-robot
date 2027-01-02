// SPDX-License-Identifier: Apache-2.0
import assert from "node:assert/strict";
import {readFileSync} from "node:fs";
import test from "node:test";
import vm from "node:vm";

const src = readFileSync(new URL("../../../../runtime/cloud/static/cloud.js", import.meta.url), "utf8");
const body = src.slice(src.indexOf("async function report("), src.indexOf("function request("));
const client = request => vm.runInNewContext(body + "\nreport", {request, atob, TextDecoder});

test("joint lookup must match both the requested mission and exact SIM step", async () => {
  const id = "run_1", key = id + "/joints/10";
  const read = frame => client((op, path) => {
    assert.equal(op, "report");
    assert.equal(path, key);
    return { run: { id }, step: 10, frame };
  })(key);
  assert.equal((await read({run_id: id, step: 10})).frame.step, 10);
  assert.equal((await read(null)).frame, null);
  for (const frame of [{run_id: id, step: 11}, {run_id: "other", step: 10}, undefined])
    await assert.rejects(read(frame), /실행 ID/);
});

test("report pages preserve UTF-8 across split characters and require a single snapshot", async () => {
  const run = "trial_4", token = "grant";
  const doc = {run: {id: run}, samples: ["한".repeat(30000)]};
  const raw = Buffer.from(JSON.stringify(doc));
  const first = raw.indexOf("한") + 1; // one UTF-8 byte in the first page
  const size = raw.length, snapshot = "pinned";
  function load(change = {}) {
    let offset = 0;
    return client(async (op, payload, session) => {
      assert.equal(session, token);
      if (offset) {
        assert.equal(op, "report_part");
        assert.equal(payload.run_id, run);
        assert.equal(payload.offset, offset);
        assert.equal(payload.snapshot, snapshot);
      } else {
        assert.equal(op, "report");
        assert.equal(payload, run);
      }
      const bytes = raw.subarray(offset, offset ? offset + 32768 : first);
      const part = {snapshot, run_id: run, offset, size, report_part: bytes.toString("base64")};
      if (offset) Object.assign(part, change);
      offset += bytes.length;
      return part;
    })(run, token);
  }
  assert.equal(JSON.stringify(await load()), JSON.stringify(doc));
  for (const error of [{offset: 0}, {run_id: "other"}, {snapshot: "changed"}, {size: size + 1}])
    await assert.rejects(load(error), /실행 ID/);
  await assert.rejects(client(() => ({run: {id: "other"}}))(run), /실행 ID/);
});
