# SPDX-License-Identifier: Apache-2.0
"""Replay native and reset-booted M4 with identical SIM DMA descriptors."""
import binascii
from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile

from emulate import (COMPLETE, CONFIG, Event, IO, Machine, REJECT, RESPONSE,
                     REV, TICK, WAITING, check, descriptors, replay)


def telegram(slot, group, fault=0, *, angle=None):
    # Independent virtual GO feedback. Never construct requests to motors.
    if angle is None:
        angle = (0.1, 0.8, -1.5)[slot % 3]
    sign = 1 if slot//3 in (0, 2) else -1
    rotor = sign * (6.33*angle + (1+slot%3)/1000)
    raw = struct.pack("<BBBhhibH", 0xfd, 0xee, 0x10 + slot % 3,
                      slot+1, group-1, round(rotor*32768/6.28318)+group, 30+slot, fault)
    crc = 0
    for byte in raw:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return raw + struct.pack("<H", crc)


def audit(batch, index):
    for part, (stamp, key, size, r1, r2, r3, data) in enumerate(struct.iter_unpack("<QI4B64s", batch)):
        ms = 100 + 20*index
        check(stamp == ms*1000+500+100*part and (size, r1, r2, r3) == (64, 0, 0, 0)
              and key == (0x130+part-1 if part else 0x110), "wrong capture envelope")
        header = struct.pack("<4B5I2BI", 1, 0x21 if part else 0x20, 0x83, 1,
                             CONFIG, 123, 456, 1, index+1, max(part-1, 0), 0, ms)
        crc = binascii.crc_hqx(struct.pack("<H", key)+data[:62], 0xffff)
        check(data[:30] == header and int.from_bytes(data[62:], "little") == crc, "IF-12 identity/CRC")
        if not part:
            check(not any(data[30:62]), "invented status or accepted command")
        else:
            check(data[60:62] == b"\x07\x00", "incomplete FB")
            for axis, (q, dq, tau, temp, fault) in enumerate(struct.iter_unpack("<hhhhH", data[30:60])):
                slot = 3*(part-1)+axis
                sign = 1 if part % 2 else -1
                check(q == (100, 800, -1500)[axis] and tau*sign > 0 and ((not dq) == (index == 1)) and
                      temp == 10*(30+slot) and not fault, "wrong leg or axis")


def verify(folder, native):
    elf = folder/"l3-observer.elf"
    abi = (folder/"abi.txt").read_text()
    check("EXEC (Executable file)" in abi and "ARM" in abi and "v7E-M" in abi, "unexpected ELF ABI")
    machine = Machine(folder)
    forbidden = ("hn_motor_encode", "go_m8010_encode", "hn_uart_start", "hn_board_take",
                 "hn_board_arm", "hn_control_begin", "hn_receive", "hn_apply", "hn_fdcan", "HAL_")
    check(not any(s.startswith(forbidden) for s in machine.names), "forbidden drive/transport path")
    samples = [b"".join(telegram(i, g) for i in range(12)) for g in range(3)]
    events = [e for n, raw in enumerate(samples) for e in descriptors(raw, n)]
    machine.reset()
    inputs, outputs = [], []

    def issue(event, expected):
        response = machine.step(event)
        inputs.append(event.pack())
        outputs.append(response)
        state, mask, seq, raw, batch = RESPONSE.unpack(response)
        check(state == expected, f"wrong verdict {state} for {event}")
        if expected != COMPLETE:
            check(not any(batch), "partial batch escaped")
        if expected == REJECT:
            check(not (mask or seq or raw), "stale reply after rejection")
        return batch

    def compare(boot=456):
        stream = struct.pack("<I", boot) + b"".join(inputs)
        result = subprocess.check_output([native], input=stream)
        check(result == b"".join(outputs), "native/ARM mismatch")
        inputs.clear()
        outputs.clear()

    issue(Event(), WAITING)
    captures = bytearray()
    for n, event in enumerate(events):
        end = n % 12 == 11
        batch = issue(event, COMPLETE if end else WAITING)
        if end:
            audit(batch, n//12)
            captures.extend(batch)
    check(machine.visits == {"Reset_Handler": 1, "hn_bench_open": 4, "hn_bench_dma": 36,
                             "go_m8010_decode": 36, "hn_encode": 15}, "missing observation path")
    compare()
    (folder/"if12.bin").write_bytes(captures)
    (folder/"go.bin").write_bytes(b"".join(samples))
    with tempfile.TemporaryDirectory() as tmp:
        src, output = Path(tmp)/"input", Path(tmp)/"replay"
        # Failures on the last sample must not leave a publishable prefix.
        damaged = bytearray(b"".join(samples))
        damaged[-1] ^= 1
        for invalid in (damaged, damaged[:-1], b""):
            src.write_bytes(invalid)
            try:
                replay(folder, src, output)
            except ValueError:
                check(not output.exists(), "unsafe replay prefix")
            else:
                raise ValueError("accepted invalid GO capture")
        replay(folder, folder/"go.bin", output)
        check(output.read_bytes() == captures, "replay did not reproduce the M4 capture")

    cases = {}
    first = events[0]
    bad = dict(crc=replace(first, data=first.data[:-1]+bytes([first.data[-1] ^ 1])),
               leg=replace(first, leg=4), pin=replace(first, pin=37),
               port=replace(first, port=1), short=replace(first, length=15),
               overflow=replace(first, length=17), uart_error=replace(first, error=1),
               stale_epoch=replace(first, epoch=6), host_reboot=replace(first, host=124),
               mcu_reboot=replace(first, mcu=457), generation=replace(first, generation=2),
               wrong_revision=replace(first, revision=REV ^ 1), wrong_config=replace(first, config=0x52370001),
               unisolated=replace(first, isolated=0), output_enable=replace(first, enables=1),
               rollback=replace(first, now=89999), future=replace(first, captured=first.now+1),
               late=replace(first, now=first.captured+500),
               idle=Event(op=TICK, now=110500), event_type=Event(op=4))
    for name, failure in bad.items():
        cases[name] = ([], failure)
    cases["duplicate"] = ([first], replace(first, now=100080, captured=100070))
    cases["missing_axis"] = (events[:11], Event(op=TICK, now=100500))
    cases["same_epoch"] = ([first], Event(epoch=7, generation=2, now=100100))
    cases["same_generation"] = ([first], Event(epoch=8, generation=1, now=100100))
    cases["link_loss"] = (events[:12], Event(op=TICK, now=120500))
    cases["round_gap"] = (events[:12], events[24])
    cases["joint_outside_model"] = ([], replace(first, data=telegram(0, 0, angle=3.539)))
    cases["joint_jump"] = ([replace(first, data=telegram(0, 0, angle=-.95)), *events[1:12]],
                           replace(events[12], data=telegram(0, 1, angle=.95)))
    for prefix, failure in cases.values():
        machine.reset()
        issue(Event(), WAITING)
        for n, e in enumerate(prefix):
            issue(e, COMPLETE if n == 11 else WAITING)
        issue(failure, REJECT)
        issue(replace(first, now=150010, captured=150000), REJECT)
        compare()

    # Cross the wrap once between groups and once during a single DMA callback.
    for start in (4294960000, 4294967000):
        machine.reset()
        issue(Event(now=start-1000), WAITING)
        wrap = bytearray()
        for n, event in enumerate(events[:24]):
            t = start + event.captured - 100000
            if start == 4294967000 and n == 7:
                t += 10  # capture before wrap, process after it
            out = issue(replace(event, captured=t & 0xffffffff, now=(t+10) & 0xffffffff),
                        COMPLETE if n % 12 == 11 else WAITING)
            if n % 12 == 11:
                expected_us = start + n//12*20000
                check(struct.unpack_from("<Q", out)[0] == expected_us+500 and
                      struct.unpack_from("<I", out, 42)[0] == expected_us//1000, "timer wrap")
                wrap.extend(out)
        issue(Event(op=TICK, now=(start+40500) & 0xffffffff), REJECT)
        compare()
    (folder/"wrap.bin").write_bytes(wrap)

    # A fault from a motor remains visible. It cannot create a drive grant.
    machine.reset()
    issue(Event(), WAITING)
    for n, event in enumerate(events[:12]):
        batch = issue(event if n != 11 else replace(event, data=telegram(11, 0, 3)),
                      COMPLETE if n == 11 else WAITING)
    check(batch[-6:-4] == b"\x03\x00" and not any(batch[16+30:16+62]), "lost axis fault")
    # New session discards a partially collected group, including after reset.
    issue(events[12], WAITING)
    issue(Event(epoch=8, generation=2, now=125000), WAITING)
    issue(events[24], REJECT)
    compare()
    machine.reset(457)
    issue(Event(), REJECT)
    issue(Event(mcu=457), WAITING)
    issue(first, REJECT)
    compare(457)
    machine.reset()
    machine.cpu.mem_write(IO+4, struct.pack("<I", 3))
    result = RESPONSE.unpack(machine.step(Event()))
    check(result[:4] == (WAITING, 0, 0, 3), "auxiliary inputs")
    for event in events[:12]:
        status = RESPONSE.unpack(machine.step(event))
    check(status[0] == COMPLETE and not any(status[4][16+30:16+62]), "auxiliary became permission")

    report = dict(board="L3", board_id=131, config=CONFIG, revision=REV, host_boot=123, mcu_boot=456,
                  generation=1, cpu="Cortex-M4", reset_verified=True, simulation_only=True,
                  hardware_approved=False, flashable=False, drive_enabled=False, restart_allowed=False,
                  tx_frames=0, native_match=True, groups=3, go_frames=36, if12_frames=15,
                  if12_sha256=sha256(captures).hexdigest(), elf_sha256=sha256(elf.read_bytes()).hexdigest(),
                  rejected=sorted(cases), visits=machine.visits, status_valid=0)
    (folder/"report.json").write_text(json.dumps(report, indent=2, sort_keys=True)+"\n")
    print(f"PASS L3 reset, 4 passive lanes, 36 GO → 15 IF-12 records, {len(cases)} rejections, 0 TX")


if __name__ == "__main__":
    verify(Path(sys.argv[1]), Path(sys.argv[2]))
