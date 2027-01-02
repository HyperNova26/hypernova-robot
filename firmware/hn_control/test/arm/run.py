# SPDX-License-Identifier: Apache-2.0
"""Run M28–M31 control and peripheral vectors on Cortex-M4 Thumb and the host."""
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys

import unicorn as uc
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def pages(n):
    return (n + 4095) & ~4095


def run(native, compiler):
    require(len(native) == 64 and any(native), "invalid 16-word native result")
    symbols = {}
    for line in Path("symbols.txt").read_text().splitlines():
        fields = line.split()
        if len(fields) in (3, 4):
            symbols[fields[-1]] = int(fields[0], 16)
            if fields[-1] == "hn_m28_results":
                require(len(fields) == 4 and int(fields[1], 16) == 64, "ARM result size")
    code, ram = symbols["__code"], symbols["__data"]
    entry, end = symbols["hn_m28_vectors"], symbols["__return_pc"]
    result = symbols["hn_m28_results"]
    text = Path("code.bin").read_bytes()
    data = Path("data.bin").read_bytes()
    require(code <= entry < end and end + 2 <= code + len(text), "ARM entry or return address")
    require(ram <= result <= symbols["__data_end"] - 64, "ARM result outside data")
    # Unicorn 2.1.4 forces M33 on initialization if UC_MODE_MCLASS is also
    # set. Select the M-profile via the concrete CPU and verify it at runtime.
    cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    require(cpu.ctl_get_cpu_model() == UC_CPU_ARM_CORTEX_M4, "unexpected emulated processor")
    cpu.mem_map(code, pages(len(text)), uc.UC_PROT_READ | uc.UC_PROT_EXEC)
    cpu.mem_write(code, text)
    writable = uc.UC_PROT_READ | uc.UC_PROT_WRITE
    cpu.mem_map(ram, pages(symbols["__data_end"] - ram), writable)
    if data:
        cpu.mem_write(ram, data)
    # The stack is separate from globals, with unmapped memory on both sides.
    top, size = 0x21100000, 64 * 1024
    cpu.mem_map(top - size, size, writable)
    cpu.reg_write(UC_ARM_REG_SP, top)
    cpu.reg_write(UC_ARM_REG_LR, end | 1)
    # Per board, three 12-axis rounds and a staggered brake sweep. The
    # partial-failure branch shares the initial hip IRQs with the mirrored host.
    expected = {"hn_board_irq": 192, "hn_uart_event": 192, "hn_fdcan_push": 10, "hn_fdcan_deliver": 4,
                "hn_support_start": 2, "hn_support_prepare": 4, "hn_support_reply": 24,
                "hn_board_protect": 22, "hn_board_partial": 30}
    visits = dict.fromkeys(expected, 0)

    def visit(_cpu, _address, _size, name):
        visits[name] += 1

    for name in expected:
        pc = symbols.get(name, 0) & ~1
        require(code <= pc < end, f"missing ARM code for {name}")
        cpu.hook_add(uc.UC_HOOK_CODE, visit, name, begin=pc, end=pc)
    cpu.emu_start(entry | 1, end, count=50_000_000)
    require(cpu.reg_read(UC_ARM_REG_PC) == end, "CPU did not return within instruction budget")
    require(cpu.reg_read(UC_ARM_REG_SP) == top, "stack imbalance")
    status = cpu.reg_read(UC_ARM_REG_R0)
    require(status == 0, f"ARM vector failed at line {status}")
    require(visits == expected, f"unexpected ARM peripheral calls: {visits}")
    raw = bytes(cpu.mem_read(result, len(native)))
    Path("result.bin").write_bytes(raw)
    require(raw == native, "ARM and native results diverged")
    report = dict(cpu="Cortex-M4", cpu_id=cpu.ctl_get_cpu_model(), mode="Thumb, soft float", unicorn=uc.__version__,
                  gcc=compiler, simulation_only=True, hardware_approved=False, native_match=True,
                  code_bytes=len(text), peripheral_calls=visits, result_words=struct.unpack("<16I", raw),
                  result_sha256=sha256(raw).hexdigest(), elf_sha256=sha256(Path("vectors.elf").read_bytes()).hexdigest())
    Path("report.json").write_text(json.dumps(report, indent=2) + "\n")
    print("M28 Cortex-M4 CPU emulation matched 16 native words", report["result_sha256"])


if __name__ == "__main__":
    run(Path(sys.argv[1]).read_bytes(), sys.argv[2])
