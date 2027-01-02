# SPDX-License-Identifier: Apache-2.0
"""Run the isolated single-leg MCU observer with passive GO reply bytes."""
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys
import tempfile

from emulate import (Target, check, reference_frames, rejected, WAITING, COMPLETE, SESSION,
                     FIRST, PERIOD, WINDOW, RAM, GPIO, DMA)

LEGS = ("FL", "FR", "RL", "RR")
EMPTY = bytes(32)


class LegTarget(Target):
    symbols_file, image_file = "leg-symbols.txt", "leg.bin"
    required = ("hn_leg_step", "leg_selector")
    forbidden = ("hn_l3_feedback_step", "hn_encode")
    layout, empty = struct.Struct("<4I32s"), EMPTY

    def select(self, lane, now=90000, identity=SESSION):
        check(self.get(self.symbols["leg_selector"]) == 0, "selector survived reset")
        self.put(self.symbols["leg_selector"], lane+1)
        return self.bind(now, identity)


def receive(t, lane, group, start, seq):
    """Each fixture round is exactly three 16-byte responses on one UART."""
    check(len(group) == 48, "expected three GO responses")
    t.step(start-1)
    raw = t.stats()[9]
    check(t.result() == (WAITING, 0, seq-1, raw, EMPTY), "stale leg sample")
    mask = 0
    for i in range(3):
        frame = group[16*i:16*(i+1)]
        t.feed(lane, frame[:7])
        t.step(start+40*i+18)
        check(t.result() == (WAITING, mask, seq-1, raw, EMPTY), "partial leg telegram")
        t.feed(lane, frame[7:])
        mask |= 1 << (3*lane+(frame[2] & 15))
        stats = t.step(start+40*(i+1))
        check(not stats[0] and stats[5] == mask, ("leg RX rejected", seq, stats))
        state, bits, count, inputs, payload = t.result()
        check((bits, inputs) == (mask, raw), "leg mask or auxiliary inputs")
        if i < 2:
            check((state, count, payload) == (WAITING, seq-1, EMPTY), "partial leg publication")
    check((state, count, mask) == (COMPLETE, seq, 7 << (3*lane)) and payload[30:] == bytes(2),
          "wrong leg publication")
    check(stats[1:5] == tuple(3*seq if i == lane else 0 for i in range(4)), "unexpected source")
    return payload[:30]


def check_period_boundaries(out, go):
    # The first complete telegram starts a leg round, independently of the
    # millisecond alignment required by the 12-axis IF-12 observer.
    earliest, expiry = PERIOD-WINDOW, PERIOD+WINDOW
    for interval in (earliest-1, earliest, expiry-1, expiry):
        t = LegTarget(out).select(0)
        receive(t, 0, go[:48], FIRST, 1)
        start = FIRST+interval
        if interval in (earliest, expiry-1):
            receive(t, 0, go[192:240], start, 2)
        else:
            t.step(start)
            t.feed(0, go[192:208])
            rejected(t, start+40)


def faults(out, go, bus):
    for selector in (0, 5):
        t = LegTarget(out)
        t.put(t.symbols["leg_selector"], selector)
        t.cpu.mem_write(t.symbols["session"], struct.pack("<4I", *SESSION))
        rejected(t, 90000)
    for pos in range(4):  # host, MCU, generation, DMA epoch
        t = LegTarget(out).select(0)
        t.put(t.symbols["session"]+4*pos, SESSION[pos]+1)
        rejected(t, FIRST)
    t = LegTarget(out).select(0)
    t.put(t.symbols["leg_selector"], 2)
    rejected(t, FIRST)
    t = LegTarget(out).select(0)
    t.step(FIRST)
    t.feed(1, go[48:55])
    rejected(t, FIRST+18)
    t = LegTarget(out).select(0)
    t.put(DMA, 8)
    rejected(t, FIRST, 4)
    t = LegTarget(out).select(0)
    t.step(FIRST)
    t.feed(0, go[:15]+bytes([go[15]^1]))
    rejected(t, FIRST+40)
    t = LegTarget(out).select(0)
    t.step(FIRST)
    t.feed(0, go[:16])
    t.step(FIRST+40)
    t.feed(0, go[:16])
    rejected(t, FIRST+80)
    t = LegTarget(out).select(0)
    rejected(t, 90000+PERIOD+WINDOW)
    t = LegTarget(out).select(0)
    receive(t, 0, go[:48], FIRST, 1)
    prior = bytes(t.cpu.mem_read(RAM, 96*1024))
    rejected(t, FIRST+40+PERIOD+WINDOW)
    t = LegTarget(out, ram=prior).select(2, identity=(123, 457, 2, 8))
    receive(t, 2, go[96:144], FIRST, 1)
    trace = [t.stats()[5]]
    start = FIRST+PERIOD
    t.step(start)
    for i in range(2):
        t.feed(2, go[288+16*i:304+16*i])
        t.step(start+40*(i+1))
    # Even an intact IF-12 feedback record for this leg cannot supply axis 3.
    t.can(bus[640:720], 0)
    t.step(start+40+WINDOW-1)
    trace.append(t.stats()[5])
    check(t.stats()[7] == 1 and t.result() == (WAITING, 192, 1, 0, EMPTY), "missing leg axis")
    t.feed(2, go[320:336])
    rejected(t, start+40+WINDOW)
    trace.append(t.stats()[5])
    t.feed(2, go[480:528])
    t.check_latched(start+PERIOD+120)
    # The same healthy three frames never complete the normal 12-axis image.
    normal = Target(out).bind()
    normal.step(FIRST)
    normal.feed(0, go[:48])
    for offset in (120, 121, 122):
        normal.step(FIRST+offset)
    check(normal.result() == (WAITING, 7, 0, 0, normal.empty), "12-axis requirement weakened")
    rejected(normal, FIRST+WINDOW)
    return trace


def verify(arm, out):
    go, bus = reference_frames(arm)
    samples = bytearray()
    for lane in range(4):
        # Deliberately straddle a millisecond boundary and TIM2 rollover.
        start = 2**32-80 if lane == 3 else FIRST+940
        t = LegTarget(out).select(lane, start-1000)
        t.put(GPIO+0x10, 0x802)
        for i in range(3):
            pos, ref = 192*i+48*lane, 400*i+80*(lane+1)+16+30
            group = go[pos:pos+48]
            if i == 1:
                group = group[32:]+group[:32]  # IDs 2, 0, 1
            payload = receive(t, lane, group, start+i*PERIOD, i+1)
            check(payload == bus[ref:ref+30] and t.result()[3] == 3, "leg reference mismatch")
            samples.extend(payload)
    check_period_boundaries(out, go)
    trace = faults(out, go, bus)
    report = dict(simulated_mmio=True, physical_authorization=False, tx_frames=0, if12_frames=0,
                  motion_allowed=False, restart_allowed=False, axes=3, go_frames=36,
                  legs=list(LEGS), masks=[7, 56, 448, 3584], mask_trace=trace,
                  reference_match=True, reset_verified=True, duplicate_rejected=True, timer_wrap=True,
                  silence_timeout=True, missing_axis_rejected=True, crc_rejected=True,
                  session_rejected=True, wrong_lane_rejected=True, normal_requires_all_axes=True,
                  go_sha256=sha256(go).hexdigest(), image_sha256=sha256((out/"leg.bin").read_bytes()).hexdigest(),
                  samples_sha256=sha256(samples).hexdigest())
    (out/"leg-samples.bin").write_bytes(samples)
    (out/"leg.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report))


def replay(out, leg, source, destination):
    lane = LEGS.index(leg)
    check(source.is_file() and not source.is_symlink(), "expected regular GO file")
    size = source.stat().st_size
    check(size > 0 and size % 48 == 0, "expected complete three-axis rounds")
    t = LegTarget(out).select(lane)
    with source.open("rb") as stream, tempfile.TemporaryFile(mode="w+") as temp:
        for i in range(size//48):
            payload = receive(t, lane, stream.read(48), FIRST+i*PERIOD, i+1)
            axes = [dict(slot=3*lane+j, q_mrad=q, dq_mrad_s=dq, tau_mNm=tau, temp_deci_c=temp_c, fault=fault)
                    for j, (q, dq, tau, temp_c, fault) in enumerate(struct.iter_unpack("<hhhhH", payload))]
            print(json.dumps(dict(simulation_only=True, leg=leg, sequence=i+1, axes=axes,
                                  tx_frames=0, motion_allowed=False)), file=temp)
        check(not stream.read(1), "unexpected trailing data")
        rejected(t, FIRST+(size//48)*PERIOD+40+WINDOW)
        temp.seek(0)
        with destination.open("x") as dest:
            for line in temp:
                dest.write(line)


if __name__ == "__main__":
    if sys.argv[1:2] == ["--replay"]:
        _, _, folder, leg, source, destination = sys.argv
        replay(Path(folder), leg, Path(source), Path(destination))
    else:
        verify(*map(Path, sys.argv[1:]))
