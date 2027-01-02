#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Run the Linux adapter and Cortex-M4 controller on two isolated virtual CPUs."""
import argparse
import binascii
from collections import namedtuple
from contextlib import ExitStack, contextmanager
import gzip
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[3]
CONTROL = ROOT / "firmware/hn_control"
sys.path[:0] = [str(CONTROL / "boards/l3/arm"), str(CONTROL / "sim")]
from emulate import IO, RAM, Machine, UC_ARM_REG_SP, check
from motor_peer import BRAKE, FOC, Motors

BOOT, FLUSH, INPUTS, ARM, SERVICE, WATCH, CAN_RX, BEGIN, TAKE, DMA, TC, RX, REPORT, BUS_OFF = range(1, 15)
OPEN, OBSERVE, COMMAND, CUT, HANDOVER = range(1, 6)
REQUEST, MCU, HOST = struct.Struct("<5I360s"), struct.Struct("<12I360s"), struct.Struct("<4I360s")
Reply = namedtuple("Reply", "ok armed halted inhibited stop confirmed answered brakes catch watchdog hold lanes data")
Batch = namedtuple("Batch", "ok count confirmed stopped data")
SESSION = (123, 456, 1)
START = 4294967000  # First 12-axis round crosses the 1 MHz timer wrap.
POSE = (100, 800, -1500, -100, 800, -1500, 100, 1000, -1500, -100, 1000, -1500)


class Controller(Machine):
    image = "l3-drive-sim.elf"
    trace = ("Reset_Handler", "hn_board_boot", "hn_fdcan_push", "hn_control_begin", "hn_board_rx",
             "hn_control_brake", "hn_support_prepare", "go_m8010_encode", "go_m8010_decode")

    def reset(self):
        self.cpu.mem_write(RAM, b"\xa5"*65536)
        self.cpu.mem_write(IO, b"\xff"*4096)
        self.cpu.reg_write(UC_ARM_REG_SP, self.sp)
        self._run(self.reset_pc)
        check(not any(self.cpu.mem_read(IO, 4)) and not any(self.cpu.mem_read(IO+4+REQUEST.size, MCU.size)),
              "stale controller output at reset")

    def step(self, op, us, a=0, b=0, c=0, data=b"", *, ok=True):
        self.cpu.mem_write(IO, struct.pack("<I", 1) + REQUEST.pack(op, us & 0xffffffff, a, b, c, data))
        self._run(self.names["l3_resume"])
        check(not any(self.cpu.mem_read(IO, 4)), "MCU did not consume the event")
        reply = Reply(*MCU.unpack(self.cpu.mem_read(IO + 4 + REQUEST.size, MCU.size)))
        check(reply.ok == ok, f"MCU op={op} at {us}: {reply[:-1]}")
        return reply


@contextmanager
def host(folder):
    # Every ARM64 reply must match the independently executed sanitizer build.
    with ExitStack() as stack:
        children = [stack.enter_context(subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE))
                    for cmd in (["qemu-aarch64", folder/"jetson-sim"], [folder/"jetson-sanitized"])]

        def send(op, us, a=0, b=0, c=0, data=b"", *, ok=True):
            request = REQUEST.pack(op, us//1000, a, b, c, data)
            answers = []
            for proc in children:
                proc.stdin.write(request)
                proc.stdin.flush()
                answers.append(proc.stdout.read(HOST.size))
            check(answers[0] == answers[1] and len(answers[0]) == HOST.size, "adapter CPU mismatch")
            batch = Batch(*HOST.unpack(answers[0]))
            check(batch.ok == ok, f"Jetson op={op} at {us}: {batch[:-1]}")
            if not ok:
                check(batch.stopped and batch.count == 1 and batch.data[:2] == b"\x80\0"
                      and not any(batch.data[72:]), "refusal emitted a partial command")
            return batch

        try:
            yield send
        finally:
            for proc in children:
                proc.stdin.close()
                check(proc.wait(timeout=5) == 0, "adapter failed")


def targets(pose=POSE):
    return b"".join(struct.pack("<hhhHH", q, 0, 0, 2500, 500) for q in pose)


def change(data, part, offset, value):
    """Mutate a field and repair the wire CRC to test semantics, not bit errors."""
    wire = bytearray(data)
    start = 72*part
    struct.pack_into("<h", wire, start+8+offset, value)
    crc = binascii.crc_hqx(wire[start:start+2] + wire[start+8:start+70], 0xffff)
    struct.pack_into("<H", wire, start+70, crc)
    return bytes(wire)


class Rig:
    def __init__(self, cpu, send, ports):
        self.cpu, self.step, self.host, self.ports = cpu, cpu.step, send, ports
        self.motors = Motors()
        cpu.reset()
        us = START-2000
        send(OPEN, us, *SESSION)
        self.step(BOOT, us, *SESSION)
        self.step(FLUSH, us)
        self.step(ARM, us+500, 1, ok=False)  # Unknown rail and safety inputs.
        self.next_service = us+1000
        self.advance(us+1000)
        check(self.step(ARM, us+1000, 1).armed, "no explicit local SIM arm")
        initial = self.step(REPORT, us+1000)
        beacon = send(OBSERVE, us+1000, data=initial.data)
        check(not beacon.confirmed and not any(beacon.data), "startup fabricated a measurement")

    def advance(self, end):
        while self.next_service <= end:
            self.step(SERVICE, self.next_service)
            self.step(INPUTS, self.next_service, 1, 7)
            self.next_service += 1000

    def deliver(self, us, batch):
        check(batch.count in (1, 4), "wrong CAN frame count")
        for i in range(batch.count):
            wire = batch.data[i*72:(i+1)*72]
            check(wire[10] == 0x84 and wire[12:16] == bytes.fromhex("0153334c"), "mixed L3 sessions")
            reply = self.step(CAN_RX, us, us & 0xffffffff, data=wire)
        return reply

    def begin(self, us, seq, recorded=None):
        self.advance(us)
        deadline = us//1000 + (recorded["remaining_ms"] if recorded else 38)
        batch = self.host(COMMAND, us, seq, us//1000, deadline, recorded["targets"] if recorded else targets())
        check(batch.count == 4 and all(struct.unpack_from("<I", batch.data, i*72+34)[0] == deadline
                                      for i in range(4)), "lease extension")
        self.deliver(us, batch)
        self.step(BEGIN, us)

    def exchange(self, us, *, mode=FOC, fault=None, recorded=None):
        for axis in range(3):
            now = us + 110*axis
            self.advance(now)
            tx = self.step(TAKE, now)
            check(tx.lanes == 15, "missing UART lane")
            lanes = [struct.unpack_from("<IBB17s", tx.data, 24*i) for i in range(4)]
            for irq, delay in ((DMA, 40), (TC, 43)):
                self.advance(now+delay)
                for token, port, _, _ in lanes:
                    self.step(irq, now+delay, port, token)
            for leg, (token, port, slot, raw) in enumerate(lanes):
                check(port == self.ports[leg] and slot == 3*leg+axis and raw[2] >> 4 == mode,
                      "wrong virtual route or motor mode")
                self.motors.accept(slot, raw, now+43)
                if recorded:
                    check(recorded["tx"][slot] == raw, "controller differs from recorded GO request")
            at = now+100
            self.advance(at)
            for token, port, slot, _ in lanes:
                q = POSE[slot]/1000
                if slot == 0:
                    if fault == "silence":
                        return self.step(WATCH, now+250)
                    if fault == "range":
                        q = 3.539
                    if fault == "jump":
                        q = .95
                raw = (recorded["rx"][slot] if recorded else self.motors.feedback(slot, q, 0., 0., at))
                bad = slot == 0 and fault in ("range", "jump", "crc")
                if bad and fault == "crc":
                    raw = raw[:-1] + bytes([raw[-1]^1])
                reply = self.step(RX, at, port, token, at & 0xffffffff, raw, ok=not bad)
                if bad:
                    return reply
        return reply

    def round(self, us, seq, recorded=None):
        self.begin(us, seq, recorded)
        ack = self.exchange(us, recorded=recorded)
        check(ack.confirmed == seq and ack.answered == 4095 and not ack.stop, "partial round")
        report = self.step(REPORT, us+400)
        result = self.host(OBSERVE, us+400, data=report.data)
        check(result.confirmed == seq and not result.count and not result.stopped, "missing host confirmation")
        expected = recorded["feedback"] if recorded else POSE
        check(tuple(struct.unpack_from("<h", result.data, i*10)[0] for i in range(12)) == expected,
              "unexpected feedback")

    def brake(self, us):
        self.step(FLUSH, us)
        done = self.exchange(us+300, mode=BRAKE)
        check(done.halted and done.brakes == 4095 and done.catch and not done.armed, "bad brake sweep")
        check(not self.step(TAKE, us+650, ok=False).lanes, "unexpected post-brake TX")
        check(not self.step(ARM, us+660, 1, ok=False).armed, "automatic restart")


def scenario(rig, case):
    first, now = START, START+20000
    rig.round(first, 1)
    rig.advance(now)
    if case == "nominal":
        rig.round(now, 2)
        now += 500
        stop = rig.deliver(now, rig.host(CUT, now))
        check(stop.stop == 1 and stop.confirmed == 2, "STOP failed")
        rig.brake(now)
    elif case in ("handover", "bus_off"):
        stop = (rig.deliver(now, rig.host(HANDOVER, now)) if case == "handover" else rig.step(BUS_OFF, now))
        check(stop.halted and stop.hold and not stop.armed, "local takeover failed")
        rig.step(FLUSH, now)
        check(rig.exchange(now+300).hold, "local 12-axis control lost")
        if case == "handover":
            check(not rig.deliver(now+700, rig.host(CUT, now+700)).hold, "priority STOP ignored")
            rig.brake(now+700)
        else:
            check(rig.step(INPUTS, now+700, 0, 7, ok=False).inhibited, "rail loss ignored")
            check(not rig.step(TAKE, now+710, ok=False).lanes, "support after rail loss")
    elif case in ("range", "jump", "silence", "crc"):
        rig.begin(now, 2)
        stop = rig.exchange(now, fault=case)
        check(stop.halted and stop.confirmed == 1 and stop.catch and not stop.hold and
              stop.stop == (7 if case == "silence" else 12), "failed axis was accepted")
        rig.brake(now + (250 if case == "silence" else 100))
    elif case in ("estop", "rail", "watchdog", "safety_stale"):
        if case == "safety_stale":
            rig.step(SERVICE, now+1000)
            stop = rig.step(SERVICE, now+2000)
            now += 2000
        elif case == "watchdog":
            now += 2000
            stop = rig.step(WATCH, now, ok=False)
        else:
            stop = rig.step(INPUTS, now, int(case != "rail"), 5 if case == "estop" else 7, ok=False)
        check(stop.halted and stop.inhibited and stop.catch and stop.watchdog == (case == "watchdog"),
              "local inhibit failed")
        rig.step(INPUTS, now+1, 1, 7, ok=False)
        check(not rig.step(TAKE, now+2, ok=False).lanes, "restoring inputs restarted motion")
    elif case == "host_silent":
        rig.advance(first+38000)
        stop = rig.step(WATCH, first+38000)
        check(stop.halted and stop.stop == 3 and stop.confirmed == 1, "expired lease retained")
        rig.brake(first+38000)
    elif case in ("partial_command", "observer_command"):
        batch = rig.host(COMMAND, now, 2, now//1000, now//1000+38, targets())
        if case == "partial_command":
            for i in range(3):
                rig.step(CAN_RX, now, now & 0xffffffff, data=batch.data[i*72:(i+1)*72])
            rig.step(BEGIN, now, ok=False)
            check(not rig.step(TAKE, now, ok=False).lanes, "partial group drove a motor")
            now = first+38000  # The old lease still expires at its original deadline.
            rig.advance(now)
            stop = rig.step(WATCH, now)
        else:
            wire = change(change(batch.data[:72], 0, 2, 0x0183), 0, 4, 1)
            stop = rig.step(CAN_RX, now, now & 0xffffffff, data=wire, ok=False)
        check(stop.halted and stop.confirmed == 1 and not stop.armed, "incomplete or mixed group")
        rig.brake(now)
    elif case in ("bad_target", "expired_grant"):
        data = targets((1300, *POSE[1:])) if case == "bad_target" else targets()
        deadline = now//1000+(0 if case == "expired_grant" else 38)
        refusal = rig.host(COMMAND, now, 2, now//1000, deadline, data, ok=False)
        stop = rig.deliver(now, refusal)
        check(stop.stop == 1 and stop.confirmed == 1, "refusal did not stop controller")
        rig.host(COMMAND, now, 2, now//1000, now//1000+38, targets(), ok=False)
        rig.brake(now)
    else:
        rig.begin(now, 2)
        rig.exchange(now)
        report = rig.step(REPORT, now+400).data
        part, offset, value = {"wrong_session": (0, 16, 2), "bad_ack": (0, 34, 1),
                               "bad_feedback": (1, 30, 3539), "jump_feedback": (1, 30, 950)}[case]
        rejection = rig.host(OBSERVE, now+400, data=change(report, part, offset, value), ok=False)
        check(rejection.confirmed == 1 and rig.deliver(now+450, rejection).stop == 1, "bad host ack")
        rig.brake(now+450)


def startup_checks(cpu, folder, ports):
    # A fresh session may only request the agreed 12-axis stance, even if
    # its lease is current. No motor has been enabled at this point.
    for offset, value in ((10, 700), (2, 1), (4, 1), (6, 2499), (8, 499)):
        with host(folder) as send:
            rig = Rig(cpu, send, ports)
            rig.advance(START)
            axes = bytearray(targets())
            struct.pack_into("<h", axes, offset, value)
            refused = send(COMMAND, START, 1, START//1000, START//1000+38, bytes(axes), ok=False)
            stop = rig.deliver(START, refused)
            check(stop.stop == 1 and not stop.confirmed, "boot accepted a non-stance command")
            rig.step(FLUSH, START)
            check(not rig.step(TAKE, START+300, ok=False).lanes, "startup emitted UART motion")
            check(not rig.step(ARM, START+400, 1, ok=False).armed, "automatic restart")


def recorded_checks(rig, source):
    # Replay the actual 12-axis targets, responses and actuator byte oracle
    # from an existing patrol. Shift the original remaining lease to the
    # emulator clock, never replay the captured CAN identity.
    count = 0
    with gzip.open(source, "rt") as stream:
        for line in stream:
            row = json.loads(line)
            if row["op"] == "begin":
                axes = b"".join(bytes.fromhex(p)[30:60] for p in row["if12"])
                record = dict(targets=axes, tx={}, rx={}, remaining_ms=row["deadline_ms"]-row["us"]//1000)
            elif row["op"] == "send":
                record["tx"].update({int(k): bytes.fromhex(v) for k, v in row["tx"].items()})
            elif row["op"] == "reply":
                slot, raw = row["args"]
                record["rx"][slot] = bytes.fromhex(raw)
            elif row["op"] == "report" and row["valid"]:
                record["feedback"] = tuple(round(x*1000) for x in row["q"])
                rig.round(START+count*20000, count+1, record)
                count += 1
    check(count > 0, "no recorded rounds")
    now = START+(count-1)*20000+500
    check(rig.deliver(now, rig.host(CUT, now)).stop == 1, "recorded patrol stop failed")
    rig.brake(now)
    return count


def run(work, source=None):
    folder = work/"drive"
    pins = json.loads((work/"pins/l3.json").read_text())
    check(pins["simulation_only"] and pins["rx_only"] and not pins["hardware_approved"] and
          not pins["drive_enabled"] and pins["can"] == "FDCAN2", "L3 boundary")
    cpu = Controller(folder)
    startup_checks(cpu, folder, pins["uart_ids"])
    cases = ("nominal", "handover", "bus_off", "range", "jump", "silence", "crc", "estop", "rail",
             "watchdog", "safety_stale", "host_silent", "bad_target", "expired_grant",
             "wrong_session", "bad_ack", "bad_feedback", "jump_feedback", "partial_command", "observer_command")
    for case in cases:
        with host(folder) as send:
            scenario(Rig(cpu, send, pins["uart_ids"]), case)
    recorded = 0
    if source:
        with host(folder) as send:
            recorded = recorded_checks(Rig(cpu, send, pins["uart_ids"]), source)
    check(all(cpu.visits.values()), "missing controller coverage")
    report = dict(simulation_only=True, hardware_approved=False, flashable=False, physical_tx_frames=0,
                  board_id=0x84, config=0x4c335301, cases=cases, recorded_rounds=recorded,
                  source_sha256=sha256(source.read_bytes()).hexdigest() if source else None,
                  recorded_motor_commands=12*recorded, visits=cpu.visits, timer_wrap=True,
                  jetson_arm64_native_match=True, actuator_support_verified=False)
    (folder/"report.json").write_text(json.dumps(report, indent=2, sort_keys=True)+"\n")
    print(f"PASS L3 SIM controller, {len(cases)} scenarios, {recorded} recorded rounds, no physical TX")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("work", type=Path)
    cli.add_argument("--bus", type=Path)
    args = cli.parse_args()
    run(args.work, args.bus)
