# SPDX-License-Identifier: Apache-2.0
"""Reset the M46 CPU image and replay raw 12-axis GO captures in virtual time."""
import argparse
from dataclasses import astuple, dataclass
from pathlib import Path
import struct
import subprocess
import tempfile

import unicorn as uc
from unicorn.arm_const import UC_ARM_REG_PC, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4

ROM, RAM, IO = 0x00100000, 0x21000000, 0x31000000
PORTS, RX = (4, 1, 3, 5), (43, 37, 27, 50)
CONFIG, REV = 0x4c330001, 0x940e998b
FIRST_US, STEP_US = 100000, 20000
MAX_GROUPS = 1 + (0xffffffff*1000 - FIRST_US)//STEP_US  # IF-12 millisecond epoch
OPEN, DMA, TICK = 1, 2, 3
WAITING, COMPLETE, REJECT = 1, 2, 3
EVENT = struct.Struct("<8I8B16s")
RESPONSE = struct.Struct("<4I400s")
READY = IO + 23*4
INPUT, OUTPUT = READY+4, READY+4+EVENT.size
# SWD, preload then configure PB2 and DE1..4 LOW, PWR clock, UCPD1_DBDIS,
# raw dock/E-stop, CAN monitor, 4 Mbps and the four RX-only lanes.
LOW = [18, 15, 12, 30, 20]
STARTUP = [1, *LOW, *LOW, 1, 1, 1, 11, 28, 4000000, *(u*256+p for u, p in zip(PORTS, RX))]


def check(ok, message):
    if not ok:
        raise ValueError(message)


@dataclass(frozen=True)
class Event:
    config: int = CONFIG
    revision: int = REV
    host: int = 123
    mcu: int = 456
    generation: int = 1
    epoch: int = 7
    captured: int = 0
    now: int = 90000
    op: int = OPEN
    leg: int = 0
    port: int = 0
    pin: int = 0
    length: int = 0
    error: int = 0
    isolated: int = 1
    enables: int = 0
    data: bytes = b""

    def pack(self):
        return EVENT.pack(*astuple(self))


def descriptors(group, index, **session):
    check(len(group) == 192, "truncated GO round")
    for i in range(12):
        leg = i//3
        capture = FIRST_US + index*STEP_US + i*40
        raw = group[16*i:16*(i+1)]
        check(raw[2] & 15 == i % 3, "wrong axis order")
        yield Event(**session, op=DMA, leg=leg, port=PORTS[leg], pin=RX[leg],
                    captured=capture & 0xffffffff, now=(capture+10) & 0xffffffff, length=16, data=raw)


class Machine:
    """Only ROM, RAM and the virtual I/O mailbox exist in the emulated CPU."""

    image = "l3-observer.elf"
    trace = ("Reset_Handler", "hn_bench_open", "hn_bench_dma", "go_m8010_decode", "hn_encode")

    def __init__(self, folder):
        elf = folder/self.image
        symbols = subprocess.check_output(["arm-none-eabi-nm", str(elf)], text=True)
        self.names = {parts[2]: int(parts[0], 16) for line in symbols.splitlines()
                      if len(parts := line.split()) == 3}
        check(self.names["__sim_io"] == IO, "unexpected board I/O address")
        with tempfile.TemporaryDirectory() as scratch:
            image = Path(scratch)/"image"
            subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", str(elf), str(image)], check=True)
            code = image.read_bytes()
        self.sp, self.reset_pc, *other = struct.unpack_from("<128I", code)
        check(self.sp == RAM+65536 and self.reset_pc == self.names["Reset_Handler"] | 1
              and set(other) == {self.names["Default_Handler"] | 1}, "invalid reset vectors")
        cpu = self.cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
        cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        check(cpu.ctl_get_cpu_model() == UC_CPU_ARM_CORTEX_M4, "wrong CPU")
        cpu.mem_map(ROM, 131072, uc.UC_PROT_READ | uc.UC_PROT_EXEC)
        cpu.mem_write(ROM, code)
        cpu.mem_map(RAM, 65536, uc.UC_PROT_READ | uc.UC_PROT_WRITE)
        cpu.mem_map(IO, 4096, uc.UC_PROT_READ | uc.UC_PROT_WRITE)
        # Every store to a control pin or virtual register is visible.
        self.writes = []
        cpu.hook_add(uc.UC_HOOK_MEM_WRITE, self._io_write, begin=IO, end=READY-1)
        self.visits = dict.fromkeys(self.trace, 0)
        for name in self.visits:
            pc = self.names[name]
            cpu.hook_add(uc.UC_HOOK_CODE, self._visit, name, begin=pc, end=pc)

    def _io_write(self, cpu, access, addr, size, value, _unused):
        self.writes.append((addr, size, value))

    def _visit(self, cpu, address, size, name):
        self.visits[name] += 1

    def _run(self, pc):
        end = self.names["l3_wait"]
        self.cpu.emu_start(pc | 1, end, count=500000)
        check(self.cpu.reg_read(UC_ARM_REG_PC) == end and
              self.sp - 8192 <= self.cpu.reg_read(UC_ARM_REG_SP) <= self.sp,
              "CPU trapped, exhausted stack or missed I/O rendezvous")

    def reset(self, boot=456):
        self.writes.clear()
        self.cpu.mem_write(RAM, b"\xa5"*65536)
        self.cpu.mem_write(IO, struct.pack("<II", boot, 0) + b"\xff"*4088)
        self.cpu.reg_write(UC_ARM_REG_SP, self.sp)
        self._run(self.reset_pc)
        check(self.writes == [(IO+8+4*i, 4, word) for i, word in enumerate(STARTUP)],
              "unsafe or out-of-order startup")
        check(not any(self.cpu.mem_read(OUTPUT, RESPONSE.size)) and
              not any(self.cpu.mem_read(READY, 4)), "old reply or request survived reset")

    def step(self, event):
        self.cpu.mem_write(READY, struct.pack("<I", 1) + event.pack())
        self._run(self.names["l3_resume"])
        check(len(self.writes) == len(STARTUP) and not any(self.cpu.mem_read(READY, 4)),
              "unexpected control write or unconsumed input")
        return bytes(self.cpu.mem_read(OUTPUT, RESPONSE.size))


def replay(folder, source, destination):
    check(source.is_file() and not source.is_symlink(), "expected a regular SIM capture")
    size = source.stat().st_size
    check(0 < size <= 192*MAX_GROUPS and not size % 192, "empty, oversized or incomplete GO capture")
    machine = Machine(folder)
    machine.reset()
    check(RESPONSE.unpack(machine.step(Event()))[0] == WAITING, "L3 bind")
    count = 0
    # Do not leave a valid-looking prefix on a bad or truncated final record.
    with source.open("rb") as stream, tempfile.TemporaryFile() as temp:
        while group := stream.read(192):
            check(count < MAX_GROUPS, "recording exceeds the simulated timer range")
            for slot, event in enumerate(descriptors(group, count)):
                state, mask, seq, _, batch = RESPONSE.unpack(machine.step(event))
                check(state == (WAITING if slot < 11 else COMPLETE), f"invalid GO round {count+1}/{slot}")
            count += 1
            check(seq == count and not mask, "lost observation")
            temp.write(batch)
        check(count > 0 and machine.visits["go_m8010_decode"] == count*12
              and machine.visits["hn_encode"] == count*5, "incomplete firmware replay")
        temp.seek(0)
        with destination.open("xb") as out:
            while data := temp.read(65536):
                out.write(data)
    print(f"L3 SIM replay: {count} rounds, {12*count} GO frames, {5*count} IF-12 records, 0 bus TX")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("folder", "source", "destination"):
        parser.add_argument(key, type=Path)
    args = parser.parse_args()
    replay(args.folder, args.source, args.destination)
