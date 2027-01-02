# SPDX-License-Identifier: Apache-2.0
"""Run the cross-built G474 reset image against deterministic MMIO fixtures."""
from hashlib import sha256
import json
import tempfile
from pathlib import Path
import struct
import sys

import unicorn as uc
from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4

ROM, RAM, GPIO, DMA, RCC, CAN = 0x08000000, 0x20000000, 0x48000000, 0x40020000, 0x40021000, 0x40006800
UART = (0x40004c00, 0x40013800, 0x40004800, 0x40005000)
# G4 message RAM, 848 bytes per instance, 28 standard + 8 extended filters.
FIFO = 0x4000a400 + 848 + 28*4 + 8*8
LOW = {18, 15, 12, 30, 20}
TIM2 = 0x40000000
RESULT = struct.Struct("<4I400s")
WAITING, COMPLETE, REJECT = 1, 2, 3
FIRST, PERIOD, WINDOW = 100000, 20000, 500
SESSION = (123, 456, 1, 7)
EMPTY = bytes(400)


def check(ok, error):
    if not ok:
        raise ValueError(error)


def reference_frames(arm):
    go, bus = (arm/"go.bin").read_bytes(), (arm/"if12.bin").read_bytes()
    check(len(go) == 576 and len(bus) == 1200, "missing M46 reference")
    return go, bus


class Target:
    symbols_file, image_file = "symbols.txt", "rx.bin"
    required = ("hn_l3_feedback_step", "hn_encode")
    forbidden = ("hn_leg_step", "leg_selector")
    layout, empty = RESULT, EMPTY

    def __init__(self, out, *, pll=True, ram=None):
        self.symbols = {row.split()[-1]: int(row.split()[0], 16)
                        for row in (out/self.symbols_file).read_text().splitlines()}
        for name in self.symbols:
            check(not name.startswith(("HAL_FDCAN_Add", "go_m8010_pack", "go_m8010_encode",
                                       "hn_motor_encode", "hn_control_begin", *self.forbidden)), name)
        for name in ("hn_bench_dma", "hn_motor_decode", "go_m8010_decode", *self.required):
            check(name in self.symbols, name)
        self.cpu = cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for base, size in [(ROM, 128*1024), (RAM, 96*1024), (DMA-0x20000, 0x23000),
                           (GPIO, 0x1000), (0xe0000000, 0x10000)]:
            cpu.mem_map(base, size)
        cpu.mem_write(ROM, (out/self.image_file).read_bytes())
        cpu.mem_write(RAM, ram if ram is not None else b"\xaa"*(96*1024))
        self.pll, self.low, self.acks = pll, set(), []
        self.put(RCC, 0x100)
        for i in range(4):
            self.put(GPIO+1024*i, 0xffffffff)
        cpu.hook_add(uc.UC_HOOK_MEM_READ, self.ready, begin=0x40000000, end=0x40021fff)
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, self.audit, begin=0x40000000, end=0x48000fff)
        cpu.reg_write(UC_ARM_REG_SP, self.get(ROM))
        self.poll = self.symbols["rx_poll"]
        cpu.hook_add(uc.UC_HOOK_CODE, self.next_poll, begin=self.poll, end=self.poll)
        self.enter = False
        cpu.emu_start(self.get(ROM+4), 0, count=1500000)

    def next_poll(self, cpu, address, size, data):
        if self.enter:
            self.enter = False
        else:
            cpu.emu_stop()

    def get(self, reg):
        return int.from_bytes(self.cpu.mem_read(reg, 4), "little")

    def put(self, reg, value):
        self.cpu.mem_write(reg, struct.pack("<I", value))

    def ready(self, cpu, access, addr, size, value, data):
        if addr == RCC:
            v = self.get(addr)
            self.put(addr, v | ((v & 0x100) << 2) | ((v & 0x1000000) << 1 if self.pll else 0))
        elif addr == RCC+8:
            self.put(addr, self.get(addr) | (self.get(addr) & 3) << 2)
        elif addr-0x1c in UART and self.get(addr-0x1c) & 5 == 5:
            self.put(addr, self.get(addr) | (1 << 22))

    def audit(self, cpu, access, addr, size, value, data):
        check(addr not in (CAN+0xcc, CAN+0xd0) and addr-0x28 not in UART, "TX register")
        if addr == DMA+4:  # IFCR clears only the indicated interrupt flags.
            self.put(DMA, self.get(DMA) & ~value)
        if addr in UART:
            check(value & 8 == 0, "UART transmitter enabled")
        if addr == CAN+0x94:
            self.acks.append(value)
        if addr >= GPIO:
            bank, offset = divmod(addr-GPIO, 1024)
            check(offset in (0, 24, 32, 36), "unexpected GPIO write")
            if offset == 24:
                check(value.bit_count() == 1 and value >= 65536, "GPIO high")
                self.low.add(16*bank + value.bit_length()-17)
            if offset == 0:
                check(self.low == LOW, "GPIO preload")
                for i in range(16):
                    mode, pin = value >> (2*i) & 3, 16*bank+i
                    if mode == 1:
                        check(pin in LOW, "unexpected output")
                    if mode == 2:
                        check(pin in (43, 37, 27, 50, 28), "unexpected alternate function")

    def validate(self):
        check(self.cpu.reg_read(UC_ARM_REG_PC) == self.poll and not any(self.stats()), "startup")
        check(self.get(0x40007008) & (1 << 14), "dead battery bias")
        check(self.get(CAN+0x18) & 0x321 == 0x320, "CAN monitor")
        check(self.get(RCC+12) == 0x01001012 and self.get(RCC+8) & 15 == 15, "clock")
        check(self.get(RCC+0x58) & 1 and self.get(TIM2) == 1 and self.get(TIM2+0x28) == 63
              and self.get(TIM2+0x2c) == 0xffffffff, "1 MHz clock")
        check(self.result() == (0, 0, 0, 0, self.empty) and not any(self.cpu.mem_read(self.symbols["session"], 16)),
              "stale reset state")
        for pin, af in [(43, 5), (37, 7), (27, 7), (50, 5), (28, 9)]:
            port = GPIO + 1024*(pin//16)
            check(self.get(port) >> (2*(pin%16)) & 3 == 2 and
                  self.get(port+32+4*((pin%16)//8)) >> (4*(pin%8)) & 15 == af, "RX mux")
        for pin in LOW:
            check(self.get(GPIO+1024*(pin//16)) >> (2*(pin%16)) & 3 == 1, "isolation")
        for i, u in enumerate(UART):
            c = DMA+8+20*i
            check((self.get(u), self.get(u+8), self.get(u+12)) == (5, 64, 16), "UART RX")
            check([self.get(c+4*j) for j in range(4)] ==
                  [161, 128, u+0x24, self.symbols["ring"]+128*i], "DMA")
            check(self.get(DMA+0x800+4*i) == (30, 24, 28, 32)[i], "DMAMUX")

    def stats(self):
        return struct.unpack("<10I", self.cpu.mem_read(self.symbols["observation"], 40))

    def feed(self, lane, packet):
        reg = DMA+12+20*lane
        used = 128-self.get(reg)
        addr = self.get(reg+8)
        end = used + len(packet)
        check(0 < len(packet) <= 128, "bad DMA feed")
        first = min(128-used, len(packet))
        self.cpu.mem_write(addr+used, packet[:first])
        if end > 128:
            self.cpu.mem_write(addr, packet[first:])
        flags = (4 if used < 64 <= end or end >= 192 else 0) | (2 if end >= 128 else 0)
        self.put(DMA, self.get(DMA) | flags << (4*lane))
        self.put(reg, 128-end % 128)

    def result(self):
        return self.layout.unpack(self.cpu.mem_read(self.symbols["publication"], self.layout.size))

    def bind(self, now=90000, identity=SESSION):
        self.validate()
        self.cpu.mem_write(self.symbols["session"], struct.pack("<4I", *identity))
        self.step(now)
        check(self.result() == (WAITING, 0, 0, 0, self.empty), "session open")
        return self

    def can(self, blob, index):
        ident, length = struct.unpack_from("<IB", blob, 8)
        check(length == 64, "fixture length")
        self.cpu.mem_write(FIFO+72*index, struct.pack("<II", ident << 18, 0x2f0000)+blob[16:80])
        self.put(CAN+0x90, 1 | index << 8)

    def step(self, now):
        self.put(TIM2+0x24, now & 0xffffffff)
        # First instruction at rx_poll, then return to next poll or latched WFI.
        self.enter = True
        self.cpu.emu_start(self.poll | 1, 0, count=500000)
        self.put(CAN+0x90, 0)
        check(self.cpu.reg_read(UC_ARM_REG_PC) == self.poll or self.stats()[0], "poll timeout")
        return self.stats()

    def check_latched(self, now):
        """Resume at the stopped PC. Calling step() would force a new poll."""
        before = self.stats()
        self.put(TIM2+0x24, now & 0xffffffff)
        self.cpu.emu_start(self.cpu.reg_read(UC_ARM_REG_PC) | 1, 0, count=500000)
        check(self.stats() == before and self.result() == (REJECT, 0, 0, 0, self.empty)
              and self.cpu.reg_read(UC_ARM_REG_PC) != self.poll, "automatic recovery after loss")


def receive(t, group, start, seq, *, split=False):
    """Four parallel UARTs, one 16-byte RX telegram per 40 us per lane."""
    check(len(group) == 192, "incomplete GO group")
    t.step(start-1)
    check(t.result() == (WAITING, 0, seq-1, t.stats()[9], EMPTY), "previous sample leaked")
    mask = 0
    for axis in range(3):
        for lane in range(4):
            pos = lane*48+axis*16
            check(group[pos+2] & 15 == axis, "wrong source order")
            t.feed(lane, group[pos:pos+(7 if split else 16)])
        if split:
            t.step(start+40*axis+18)
            check(t.result() == (WAITING, mask, seq-1, t.stats()[9], EMPTY), "fragment consumed")
            for lane in range(4):
                pos = lane*48+axis*16
                t.feed(lane, group[pos+7:pos+16])
        mask |= 0x249 << axis
        stats = t.step(start+40*(axis+1))
        check(not stats[0] and stats[5] == mask, ("lane mask", seq, stats))
        state, bits, count, raw, capture = t.result()
        check(raw == stats[9], "raw inputs")
        if axis < 2:
            check((state, bits, count, capture) == (WAITING, mask, seq-1, EMPTY), "partial publication")
    check((state, bits, count) == (COMPLETE, 0, seq), "missing complete publication")
    return capture


def rejected(t, now, fault=6):
    stats = t.step(now)
    check(stats[0] == fault and not stats[5] and t.result() == (REJECT, 0, 0, 0, t.empty)
          and t.cpu.reg_read(UC_ARM_REG_PC) != t.poll,
          ("fault did not invalidate sample", stats, t.result()[:4]))


def missing_response(out, go, missing, delay):
    t = Target(out).bind()
    receive(t, go[:192], FIRST, 1)
    trace = [t.stats()[5]]
    start = FIRST+PERIOD
    t.step(start-1)
    for lane in range(4):
        size = 48 if lane < 3 else 48-16*missing
        if size:
            t.feed(lane, go[192+48*lane:192+48*lane+size])
    for offset in (120, 121, 122):
        t.step(start+offset)
    trace.append(t.stats()[5])
    mask = (1 << (12-missing))-1
    check(trace == [4095, mask] and t.result() == (WAITING, mask, 1, 0, EMPTY), "missing axis")
    if missing == 1:
        t.feed(3, go[368:384])
    if delay < WINDOW:
        t.step(start+delay)
        check(t.result()[:3] == (COMPLETE, 0, 2), "valid last axis rejected")
        return t.result()[4]
    rejected(t, start+delay)
    trace.append(t.stats()[5])
    # A full next round must not reopen the failed session.
    for lane in range(4):
        t.feed(lane, go[384+48*lane:432+48*lane])
    t.check_latched(start+PERIOD+120)
    trace.append(t.stats()[5])
    return trace


def faults(out, go, reference):
    first = go[:192]
    for reg, flags, fault in [(DMA, 6, 4), (DMA, 8 << 12, 4), (UART[2]+28, 8, 4),
                              (CAN+0x50, 4, 5), (CAN+0x50, 1 << 19, 5)]:
        bad = Target(out).bind()
        receive(bad, first, FIRST, 1)
        bad.put(reg, flags)
        rejected(bad, FIRST+200, fault)
    check(Target(out, pll=False).stats()[0] == 1, "missing PLL timeout")

    # A valid previous sample and a late twelfth axis must never fill a gap.
    check(missing_response(out, go, 1, WINDOW-1) == reference[400:800], "deadline boundary")
    missing_axis = missing_response(out, go, 1, WINDOW)
    missing_leg = missing_response(out, go, 3, WINDOW)

    t = Target(out).bind()
    receive(t, first, FIRST, 1)
    prior = bytes(t.cpu.mem_read(RAM, 96*1024))
    t.step(FIRST+PERIOD+WINDOW-1)
    check(t.result() == (WAITING, 0, 1, 0, EMPTY), "idle stale sample")
    rejected(t, FIRST+PERIOD+WINDOW)
    restarted = Target(out, ram=prior).bind(identity=(123, 457, 2, 8))
    fresh = receive(restarted, first, FIRST, 1)
    check(fresh != reference[:400] and struct.unpack_from("<III", fresh, 24) == (123, 457, 2),
          "old session after reset")

    pre = Target(out)
    pre.feed(0, go[:16])
    rejected(pre, 85000)
    t = Target(out).bind()
    rejected(t, 90000+PERIOD+WINDOW)
    t = Target(out).bind()
    t.step(FIRST)
    t.feed(0, go[:7])
    t.step(FIRST+20)
    rejected(t, FIRST+WINDOW)  # Even an unfinished first telegram must expire.
    t = Target(out).bind()
    t.feed(0, go[:16])
    rejected(t, FIRST)  # Unobserved DMA interval exceeds the sample window.
    t = Target(out).bind()
    t.step(FIRST)
    t.feed(0, go[:16])
    t.step(FIRST+40)
    t.feed(0, go[:16])
    rejected(t, FIRST+80)
    t = Target(out).bind()
    t.step(FIRST)
    t.feed(0, go[:15]+bytes([go[15]^1])+go[:16])
    rejected(t, FIRST+80)
    t = Target(out).bind()
    receive(t, first, FIRST, 1)
    t.put(t.symbols["session"]+12, 8)
    rejected(t, FIRST+200)
    t = Target(out).bind()
    rejected(t, 89999)
    return dict(missing_axis=missing_axis, missing_leg=missing_leg)


def replay(out, source, destination):
    check(source.is_file() and not source.is_symlink(), "expected regular GO file")
    size = source.stat().st_size
    check(0 < size <= 192*(1+(0xffffffff*1000-FIRST)//PERIOD) and size % 192 == 0, "invalid GO length")
    t = Target(out).bind()
    with source.open("rb") as stream, tempfile.TemporaryFile() as temp:
        for index in range(size//192):
            temp.write(receive(t, stream.read(192), FIRST+index*PERIOD, index+1))
        check(not stream.read(1) and t.stats()[1:5] == (size//64,)*4, "replay length")
        rejected(t, FIRST+size//192*PERIOD+WINDOW)
        temp.seek(0)
        with destination.open("xb") as dest:
            while data := temp.read(65536):
                dest.write(data)
    print(f"L3 register replay: {size//192} rounds, {size//16} GO frames, 0 bus TX")


def verify(arm, out):
    go, bus = reference_frames(arm)
    t = Target(out).bind()
    t.put(GPIO+0x10, 0x802)
    capture = bytearray()
    for group in range(3):
        start = FIRST+group*PERIOD
        capture.extend(receive(t, go[192*group:192*group+192], start, group+1, split=True))
        for part in range(5):
            i = group*5+part
            t.can(bus[80*i:80*i+80], i%3)
            stats = t.step(start+500+100*part)
            check(stats == (0, *[3*(group+1)]*4, 0, 0, i+1, group+1, 3), ("decode", stats))
            check(t.result() == (WAITING, 0, group+1, 3, EMPTY), "monitored CAN supplied GO data")
    check(capture == bus and t.acks == [0, 1, 2]*5, "IF-12 mismatch or wrong FIFO ACK")
    t.can(bus[:79]+bytes([bus[79]^1]), 0)
    check(t.step(start+1000) == (0, 9, 9, 9, 9, 0, 1, 15, 3, 3), "CAN CRC")
    masks = faults(out, go, bus)
    rollover = 4294967000
    wrap = Target(out).bind(rollover-1000)
    wrapped = b"".join(receive(wrap, go[i*192:i*192+192], rollover+i*PERIOD, i+1) for i in range(2))
    check(wrapped == (arm/"wrap.bin").read_bytes(), "timer wrap")
    report = dict(cpu="Cortex-M4", simulated_mmio=True, physical_authorization=False,
                  tx_frames=0, motion_allowed=False, restart_allowed=False,
                  axes=12, go_frames=36, if12_frames=15, ring_wrap=True, raw_aux_only=True,
                  go_sha256=sha256(go).hexdigest(), if12_sha256=sha256(capture).hexdigest(),
                  image_sha256=sha256((out/"rx.bin").read_bytes()).hexdigest(),
                  common_feedback=True, reference_match=True, timer_wrap=True, reset_verified=True,
                  crc_rejected=True, missing_axis_rejected=True, silent_lane_rejected=True,
                  duplicate_rejected=True, silence_timeout=True, fault_cases=6,
                  sample_window_us=WINDOW, mask_trace=masks)
    (out/"if12.bin").write_bytes(capture)
    (out/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report))


if __name__ == "__main__":
    if sys.argv[1:2] == ["--replay"]:
        replay(*map(Path, sys.argv[2:]))
    else:
        verify(*map(Path, sys.argv[1:]))
