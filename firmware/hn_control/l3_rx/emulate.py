# SPDX-License-Identifier: Apache-2.0
"""Run the cross-built G474 reset image against deterministic MMIO fixtures."""
import json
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


def check(ok, error):
    if not ok:
        raise ValueError(error)


class Target:
    def __init__(self, out, *, pll=True):
        self.symbols = {row.split()[-1]: int(row.split()[0], 16)
                        for row in (out/"symbols.txt").read_text().splitlines()}
        for name in self.symbols:
            check(not name.startswith(("HAL_FDCAN_Add", "go_m8010_pack", "hn_encode")), name)
        self.cpu = cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for base, size in [(ROM, 128*1024), (RAM, 96*1024), (DMA-0x20000, 0x23000),
                           (GPIO, 0x1000), (0xe0000000, 0x10000)]:
            cpu.mem_map(base, size)
        cpu.mem_write(ROM, (out/"rx.bin").read_bytes())
        cpu.mem_write(RAM, b"\xaa"*(96*1024))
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
        for b in packet:
            self.cpu.mem_write(self.get(reg+8)+used, bytes([b]))
            used = (used+1) % 128
        self.put(reg, 128-used)

    def can(self, blob, index):
        ident, length = struct.unpack_from("<IB", blob, 8)
        check(length == 64, "fixture length")
        self.cpu.mem_write(FIFO+72*index, struct.pack("<II", ident << 18, 0x2f0000)+blob[16:80])
        self.put(CAN+0x90, 1 | index << 8)

    def step(self):
        # First instruction at rx_poll, then return to next poll or latched WFI.
        self.enter = True
        self.cpu.emu_start(self.poll | 1, 0, count=150000)
        self.put(CAN+0x90, 0)
        check(self.cpu.reg_read(UC_ARM_REG_PC) == self.poll or self.stats()[0], "poll timeout")
        return self.stats()


def verify(arm, out):
    go, bus = (arm/"go.bin").read_bytes(), (arm/"if12.bin").read_bytes()
    check(len(go) >= 576 and len(bus) >= 1200, "missing M46 reference")
    t = Target(out)
    t.validate()
    t.put(GPIO+0x10, 0x802)
    for group in range(3):
        for lane in range(4):
            pos = group*192 + lane*48
            t.feed(lane, go[pos:pos+7])
        check(t.step()[1:5] == (3*group,)*4, "partial frame")
        for lane in range(4):
            pos = group*192 + lane*48
            t.feed(lane, go[pos+7:pos+48])
        for part in range(5):
            i = group*5+part
            t.can(bus[80*i:80*i+80], i%3)
            stats = t.step()
            check(stats == (0, *[3*(group+1)]*4, 4095, 0, i+1, group+1, 3), ("decode", stats))
    check(t.acks == [0, 1, 2]*5, "wrong FIFO ACK")
    t.feed(0, bytes([go[0]^1])+go[1:16]+go[:16])
    t.can(bus[:79]+bytes([bus[79]^1]), 0)
    check(t.step() == (0, 10, 9, 9, 9, 4095, 17, 15, 3, 3), "corrupt packet resync")
    for reg, flags, fault in [(DMA, 6, 4), (DMA, 8 << 12, 4), (UART[2]+28, 8, 4),
                              (CAN+0x50, 4, 5), (CAN+0x50, 1 << 19, 5)]:
        bad = Target(out)
        bad.put(reg, flags)
        check(bad.step()[0] == fault, "missing fault latch")
    check(Target(out, pll=False).stats()[0] == 1, "missing PLL timeout")
    report = dict(cpu="Cortex-M4", simulated_mmio=True, physical_authorization=False,
                  tx_frames=0, axes=12, go_frames=36, if12_frames=15, ring_wrap=True,
                  crc_resync=True, fault_cases=6, raw_aux_only=True)
    (out/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps(report))


if __name__ == "__main__":
    verify(*map(Path, sys.argv[1:]))
