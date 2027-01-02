// SPDX-FileCopyrightText: 2026 HYPERNOVA contributors
// SPDX-License-Identifier: Apache-2.0
// /localization/status (hn_interfaces/LocalizationStatus) and its details on /diagnostics
// (adapters/localization_status.py, docs/interfaces/localization-status.md).
import { describe, expect, it } from "vitest";
import { localizationDetail } from "../src/model";
import { Telemetry } from "../src/store";

const odomT = 1_763_190_512.25;
const status = (code: number, t = odomT) => ({
  header: {
    stamp: { sec: Math.floor(t), nanosec: Math.round((t % 1) * 1e9) },
    frame_id: "pair360_map",
  },
  status: code,
});
const diagnostics = (
  values: Record<string, string>,
  name = "localization/state",
) => ({
  header: { stamp: { sec: 1_795_000_000, nanosec: 0 } }, // wall time, ignored
  status: [
    {
      level: new Uint8Array([0]),
      name: "some_driver/health", // other nodes share /diagnostics
      message: "ok",
      hardware_id: "",
      values: [{ key: "code", value: "9" }],
    },
    {
      level: new Uint8Array([0]),
      name,
      message: values.state,
      hardware_id: "hn_v1_hyper",
      values: Object.entries(values).map(([key, value]) => ({ key, value })),
    },
  ],
});

describe("localization details on /diagnostics", () => {
  it("reads code, reason, rate and sim_t from the localization/state entry only", () => {
    const d = localizationDetail(
      diagnostics({
        code: "1",
        state: "TRACKING",
        reason: "ok",
        sim_t: "1763190512.250",
        rate_hz: "10.0",
      }),
      5,
    );
    expect(d).toMatchObject({ code: 1, reason: "ok", rate: 10, received: 5 });
    expect(d?.t).toBeCloseTo(odomT);
  });
  it("ignores arrays from other nodes", () => {
    expect(
      localizationDetail(diagnostics({ code: "1" }, "other/state"), 0),
    ).toBeUndefined();
  });
});

describe("store: LocalizationStatus with /diagnostics", () => {
  it("shows the status from header + status alone, timed by header.stamp", () => {
    const t = new Telemetry();
    t.ingest("status", status(1));
    expect(t.localization).toMatchObject({ code: 1, label: "TRACKING" });
    expect(t.localization?.t).toBeCloseTo(odomT);
    expect(t.localization?.reason).toBeUndefined();
    expect(t.localization?.issue).toBeUndefined();
  });
  it("adds reason and rate from the matching details, in either order", () => {
    const t = new Telemetry();
    t.ingest("status", status(1));
    t.ingest(
      "diagnostics",
      diagnostics({
        code: "1",
        reason: "ok",
        rate_hz: "10.0",
        sim_t: String(odomT),
      }),
    );
    expect(t.localization).toMatchObject({
      label: "TRACKING",
      reason: "ok",
      rate: 10,
    });
    t.ingest("status", status(1));
    expect(t.localization).toMatchObject({ reason: "ok", rate: 10 });
  });
  it("does not attach details of another state or another odometry time", () => {
    const t = new Telemetry();
    t.ingest(
      "diagnostics",
      diagnostics({ code: "1", reason: "ok", sim_t: String(odomT) }),
    );
    t.ingest("status", status(5));
    expect(t.localization?.label).toBe("INPUT_TIMEOUT");
    expect(t.localization?.reason).toBeUndefined();
    t.ingest("status", status(1, odomT + 1));
    expect(t.localization?.label).toBe("TRACKING");
    expect(t.localization?.reason).toBeUndefined();
    t.ingest(
      "diagnostics",
      diagnostics({ code: "5", reason: "no_odom", sim_t: String(odomT) }),
    );
    expect(t.localization?.reason).toBeUndefined();
  });
  it("matches details without an odometry time on the code alone", () => {
    const t = new Telemetry();
    t.ingest("status", status(0, 1_795_000_000)); // no odometry yet: publish time
    t.ingest("diagnostics", diagnostics({ code: "0", reason: "waiting_odom" }));
    expect(t.localization).toMatchObject({
      label: "ACQUIRING",
      reason: "waiting_odom",
    });
  });
});
