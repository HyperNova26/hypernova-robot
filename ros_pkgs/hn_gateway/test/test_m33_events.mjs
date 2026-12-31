// SPDX-License-Identifier: Apache-2.0
// Test the event stream used by the dashboard with controlled page arrival order.
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import vm from "node:vm";

const source = readFileSync(new URL("../hn_gateway/static/app.js", import.meta.url), "utf8");
const code = source.slice(source.indexOf("function eventFeed()"), source.indexOf("const feed = eventFeed();"));
const feed = () => vm.runInNewContext(code + "\neventFeed()", { replay: null });
const row = (id) => ({ id, kind: id === 155 ? "INCIDENT" : "INFO" });
const page = (start, count) => Array.from({ length: count }, (_, n) => row(n + start));
const view = (events, ack_version = 0, event_stream = "A") => ({ events, ack_version, event_stream });
const flush = () => new Promise(setImmediate);

test("a long disconnect is paged without hiding recent live alarms or double-counting overlap", async () => {
  const f = feed(), requests = [], incoming = view(page(397, 100));
  incoming.events[99].kind = "INCIDENT";
  const load = async (cursor) => {
    requests.push(cursor);
    if (requests.length === 1) throw Error("offline");
    return page(cursor + 1, 200);
  };
  f.read(view(page(1, 7)), load);
  for (let i = 0; i < 3; i++) {
    const now = f.read(incoming, load);
    assert.ok(f.recovering());
    assert.equal(now.at(-1).kind, "INCIDENT");
    f.read(incoming, load);
    await flush();
  }
  const all = f.read(incoming, load);
  assert.ok(!f.recovering());
  assert.deepEqual(requests, [7, 7, 207]);
  assert.deepEqual(Array.from(all, e => e.id), page(1, 496).map(e => e.id));
  assert.deepEqual(Array.from(all.filter(e => e.kind === "INCIDENT"), e => e.id), [155, 496]);
});

test("acknowledging an older incident in another tab refreshes the memo and cannot be rolled back", async () => {
  const f = feed(), received = view(page(181, 100));
  const incident = row(155);
  let pending;
  f.read(received, () => new Promise(resolve => pending = resolve));
  const changed = view(received.events, 1);
  const ack = { ...incident, ack_by: "owner", note: "confirmed" };
  f.read(changed, async () => page(1, 200).map(e => e.id === ack.id ? ack : e));
  await flush();
  pending(page(1, 200));
  await flush();
  f.merge([incident]);
  const all = f.read(changed, assert.fail);
  assert.equal(all.length, 280);
  assert.equal(all[154].note, "confirmed");
});

test("a console restart invalidates a pending page even if its acknowledgement version is identical", async () => {
  const f = feed();
  let pending;
  f.read(view(page(300, 100)), () => new Promise(resolve => pending = resolve));
  const fresh = view([{ id: 1, kind: "NORMAL" }], 0, "B");
  f.read(fresh, assert.fail);
  pending(page(1, 200));
  await flush();
  const now = f.read(fresh, assert.fail);
  assert.equal(now.length, 1);
  assert.equal(now[0].kind, "NORMAL");
});
