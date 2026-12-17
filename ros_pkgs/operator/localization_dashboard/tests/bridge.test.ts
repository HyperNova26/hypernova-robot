// SPDX-FileCopyrightText: 2026 HYPERNOVA contributors
// SPDX-License-Identifier: Apache-2.0
import { afterEach, expect, it, vi } from "vitest";
import { connect } from "../src/bridge";
import { Telemetry } from "../src/store";
import { parse } from "@foxglove/rosmsg";
import { MessageWriter } from "@foxglove/rosmsg2-serialization";
class FakeSocket {
  static latest: FakeSocket;
  onopen?: (event: any) => void;
  onclose?: (event: any) => void;
  onerror?: (event: any) => void;
  onmessage?: (event: any) => void;
  binaryType = "";
  sent: string[] = [];
  constructor() {
    FakeSocket.latest = this;
  }
  close() {
    this.onclose?.({ code: 1000 });
  }
  send(data: string) {
    this.sent.push(data);
  }
}
afterEach(() => {
  vi.unstubAllGlobals();
  vi.useRealTimers();
});
it("ignores late events from a closed connection after switching sessions", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  stop();
  s.connection = "UI 시험 · 합성 데이터";
  s.lastReceived = 100;
  FakeSocket.latest.onclose?.({ code: 1000 });
  FakeSocket.latest.onopen?.({});
  FakeSocket.latest.onerror?.({ error: new Error("old session") });
  FakeSocket.latest.onmessage?.({
    data: JSON.stringify({
      op: "serverInfo",
      name: "old server",
      capabilities: [],
    }),
  });
  expect(s.connection).toBe("UI 시험 · 합성 데이터");
  expect(s.lastReceived).toBe(100);
  expect(s.error).toBe("");
});
it("reports a genuine bridge close while connected", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  FakeSocket.latest.onopen?.({});
  FakeSocket.latest.onclose?.({ code: 1006 });
  expect(s.connection).toBe("연결 종료");
  expect(s.link).toBe("closed");
  expect(s.error).toContain("끊겼습니다");
  expect(s.lastReceived).toBe(0);
  stop();
  expect(s.link).toBe("idle");
});
it("tells a refused address apart from a dropped bridge", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  FakeSocket.latest.onerror?.({});
  FakeSocket.latest.onclose?.({ code: 1006 });
  expect(s.connection).toBe("연결 실패");
  expect(s.link).toBe("failed");
  expect(s.error).toContain("ws://localhost:8765에 연결하지 못했습니다");
  stop();
});
it("decodes an advertised custom status layout instead of assuming the message fields", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  s.config.statusField = "state";
  const stop = connect(s);
  const schema = "uint8 state\n",
    socket = FakeSocket.latest;
  socket.onmessage?.({
    data: JSON.stringify({
      op: "advertise",
      channels: [
        {
          id: 7,
          topic: s.config.status,
          encoding: "cdr",
          schemaEncoding: "ros2msg",
          schemaName: "hn_interfaces/msg/LocalizationStatus",
          schema,
        },
      ],
    }),
  });
  const subscription = JSON.parse(socket.sent[0]).subscriptions[0];
  expect(subscription.channelId).toBe(7);
  const payload = new MessageWriter(parse(schema, { ros2: true })).writeMessage(
    { state: 4 },
  );
  const wire = new Uint8Array(13 + payload.length);
  wire[0] = 1;
  new DataView(wire.buffer).setUint32(1, subscription.id, true);
  wire.set(payload, 13);
  socket.onmessage?.({ data: wire.buffer });
  expect(s.localization?.label).toBe("STALE_INPUT");
  expect(s.localization?.t).toBeUndefined();
  expect(s.receiving).toBe(false);
  stop();
});
it("rejects a topic whose advertised message type differs from the contract", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  FakeSocket.latest.onmessage?.({
    data: JSON.stringify({
      op: "advertise",
      channels: [
        {
          id: 7,
          topic: s.config.status,
          encoding: "cdr",
          schemaEncoding: "ros2msg",
          schemaName: "std_msgs/msg/String",
          schema: "string data\n",
        },
      ],
    }),
  });
  expect(s.error).toContain("hn_interfaces/LocalizationStatus");
  expect(FakeSocket.latest.sent).toHaveLength(0);
  stop();
});
// hn_interfaces/msg/LocalizationStatus and diagnostic_msgs/msg/DiagnosticArray as foxglove_bridge
// advertises them (ros2msg with dependencies).
const timeDeps = `================================================================================
MSG: std_msgs/Header
builtin_interfaces/Time stamp
string frame_id
================================================================================
MSG: builtin_interfaces/Time
int32 sec
uint32 nanosec
`;
const localizationSchema =
  `std_msgs/Header header
uint8 STATUS_ACQUIRING = 0
uint8 STATUS_TRACKING = 1
uint8 STATUS_DEGRADED = 2
uint8 STATUS_LOST = 3
uint8 STATUS_STALE_INPUT = 4
uint8 STATUS_INPUT_TIMEOUT = 5
uint8 status
` + timeDeps;
const diagnosticSchema =
  `std_msgs/Header header
DiagnosticStatus[] status
` +
  timeDeps +
  `================================================================================
MSG: diagnostic_msgs/DiagnosticStatus
byte OK=0
byte WARN=1
byte ERROR=2
byte STALE=3
byte level
string name
string message
string hardware_id
KeyValue[] values
================================================================================
MSG: diagnostic_msgs/KeyValue
string key
string value
`;
function advertise(
  socket: FakeSocket,
  channels: { id: number; topic: string; schemaName: string; schema: string }[],
) {
  socket.onmessage?.({
    data: JSON.stringify({
      op: "advertise",
      channels: channels.map((c) => ({
        ...c,
        encoding: "cdr",
        schemaEncoding: "ros2msg",
      })),
    }),
  });
}
function deliver(
  socket: FakeSocket,
  subscription: number,
  schema: string,
  message: any,
) {
  const payload = new MessageWriter(parse(schema, { ros2: true })).writeMessage(
    message,
  );
  const wire = new Uint8Array(13 + payload.length);
  wire[0] = 1;
  new DataView(wire.buffer).setUint32(1, subscription, true);
  wire.set(payload, 13);
  socket.onmessage?.({ data: wire.buffer });
}
it("reads LocalizationStatus with its details from /diagnostics", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  const socket = FakeSocket.latest;
  advertise(socket, [
    {
      id: 7,
      topic: "/localization/status",
      schemaName: "hn_interfaces/msg/LocalizationStatus",
      schema: localizationSchema,
    },
    {
      id: 8,
      topic: "/diagnostics",
      schemaName: "diagnostic_msgs/msg/DiagnosticArray",
      schema: diagnosticSchema,
    },
  ]);
  expect(s.error).toBe("");
  const subs = new Map<number, number>(
    socket.sent.flatMap((d) =>
      JSON.parse(d).subscriptions.map((x: any) => [x.channelId, x.id]),
    ),
  );
  const header = {
    stamp: { sec: 1_763_190_512, nanosec: 250_000_000 },
    frame_id: "pair360_map",
  };
  deliver(socket, subs.get(7)!, localizationSchema, { header, status: 2 });
  expect(s.localization).toMatchObject({ code: 2, label: "DEGRADED" });
  expect(s.localization?.t).toBeCloseTo(1_763_190_512.25);
  deliver(socket, subs.get(8)!, diagnosticSchema, {
    header: { stamp: { sec: 1_795_000_000, nanosec: 0 }, frame_id: "" },
    status: [
      {
        level: 1,
        name: "localization/state",
        message: "DEGRADED",
        hardware_id: "hn_v1_hyper",
        values: [
          { key: "code", value: "2" },
          { key: "reason", value: "low_rate" },
          { key: "sim_t", value: "1763190512.250" },
          { key: "rate_hz", value: "3.5" },
        ],
      },
    ],
  });
  expect(s.error).toBe("");
  expect(s.localization).toMatchObject({
    label: "DEGRADED",
    reason: "low_rate",
    rate: 3.5,
  });
  // The state is latched for new bags; the shared /diagnostics is not.
  expect(s.latched.has("/localization/status")).toBe(true);
  expect(s.latched.has("/diagnostics")).toBe(false);
  stop();
});
it("rejects the old DiagnosticArray on /localization/status", () => {
  vi.useFakeTimers();
  vi.stubGlobal("WebSocket", FakeSocket);
  const s = new Telemetry();
  const stop = connect(s);
  advertise(FakeSocket.latest, [
    {
      id: 7,
      topic: "/localization/status",
      schemaName: "diagnostic_msgs/msg/DiagnosticArray",
      schema: diagnosticSchema,
    },
  ]);
  expect(s.error).toContain("hn_interfaces/LocalizationStatus");
  expect(FakeSocket.latest.sent).toHaveLength(0);
  stop();
});
