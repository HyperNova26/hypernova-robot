# SPDX-License-Identifier: Apache-2.0
"""Check the exact packaged ARM objects against the host, without peripherals."""
from hashlib import sha256
import json
from pathlib import Path
import struct
import sys

import unicorn as uc
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_PC, UC_ARM_REG_R0,
                               UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4)


def require(ok, label):
    if not ok:
        raise ValueError(label)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def execute(work, native):
    names = {}
    for line in (work/"symbols.txt").read_text().splitlines():
        fields = line.split()
        if len(fields) in (3, 4):
            names[fields[-1]] = int(fields[0], 16)
            if fields[-1] == "hn_m43_results":
                require(int(fields[1], 16) == len(native) == 416, "unexpected output size")
    cpu = uc.Uc(uc.UC_ARCH_ARM, uc.UC_MODE_THUMB)
    cpu.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
    require(cpu.ctl_get_cpu_model() == UC_CPU_ARM_CORTEX_M4, "wrong CPU")
    code = (work/"code.bin").read_bytes()
    data = (work/"data.bin").read_bytes()
    base, ram, end = names["__code"], names["__data"], names["__return_pc"]
    require(base == 0x00100000 and ram == 0x21000000 and base < end < base+len(code), "emulator layout")
    cpu.mem_map(base, (len(code)+4095) & ~4095, uc.UC_PROT_READ | uc.UC_PROT_EXEC)
    cpu.mem_write(base, code)
    writable = uc.UC_PROT_READ | uc.UC_PROT_WRITE
    cpu.mem_map(ram, (names["__data_end"]-ram+4095) & ~4095, writable)
    if data:
        cpu.mem_write(ram, data)
    top = 0x21100000
    cpu.mem_map(top-65536, 65536, writable)
    cpu.reg_write(UC_ARM_REG_SP, top)
    cpu.reg_write(UC_ARM_REG_LR, end | 1)
    visits = dict.fromkeys(("hn_m43_open", "hn_m43_dma", "hn_bench_open", "hn_bench_dma", "go_m8010_decode"), 0)

    def seen(_cpu, _address, _size, name):
        visits[name] += 1

    for name in visits:
        pc = names[name] & ~1
        cpu.hook_add(uc.UC_HOOK_CODE, seen, name, begin=pc, end=pc)
    cpu.emu_start(names["hn_m43_vectors"] | 1, end, count=5_000_000)
    require(cpu.reg_read(UC_ARM_REG_PC) == end and cpu.reg_read(UC_ARM_REG_SP) == top, "incomplete ARM execution")
    status = cpu.reg_read(UC_ARM_REG_R0)
    require(status == 0, f"ARM check failed at vectors.c line {status}")
    require(all(visits.values()) and visits["go_m8010_decode"] == 32, "incomplete capture path")
    result = bytes(cpu.mem_read(names["hn_m43_results"], len(native)))
    require(result == native, "native and Cortex-M4 observations differ")
    return visits, result


def check_object(folder):
    abi = (folder/"abi.txt").read_text()
    require("REL (Relocatable file)" in abi and "ARM" in abi and "v7E-M" in abi, "wrong object ABI")
    exports = set()
    for line in (folder/"symbols.txt").read_text().splitlines():
        *_, kind, name = line.split()
        if kind == "U":
            require(name.startswith("__aeabi_") or name in ("memset", "memcpy"), "unexpected dependency "+name)
        elif kind.isupper():
            exports.add(name)
        require(not any(s in name.lower() for s in ("encode", "uart_start", "fdcan", "hal_", "transmit",
                                                    "reset_handler", "isr_vector")), "forbidden symbol "+name)
    require(exports == {"hn_m43_open", "hn_m43_dma"}, "unexpected passive API")
    return sorted(exports)


def check_board(board, profile, out):
    work, folder = Path(board), out/board
    exports = check_object(folder)
    raw = (work/"native.bin").read_bytes()
    visits, capture = execute(work, raw)
    (folder/"observations.bin").write_bytes(capture)
    identity, config, revision, valid, faults, rx, rejected, ports = struct.unpack_from("<8I", raw)
    require([identity, config, revision] == [profile[key] for key in ("board", "config", "revision")],
            "board header differs from profile")
    require(list(rx.to_bytes(4, "little")) == profile["rx"] and
            list(ports.to_bytes(4, "little")) == profile["uart_ids"], "wrong lane or RX pin")
    require((valid, faults, rejected) == (12, 12, 63), "missing vectors")
    return dict(object=f"{board}/passive.o", sha256=digest(folder/"passive.o"), board=identity,
                config=config, revision=revision, header_sha256=digest(work/"profile.h"),
                rx=profile["rx"], uart_ids=profile["uart_ids"], valid_axes=valid, motor_faults=faults,
                rejected=rejected, native_match=True, observations_sha256=sha256(raw).hexdigest(),
                tx_symbols=[], exports=exports, cpu_calls=visits)


if __name__ == "__main__":
    dest = Path(sys.argv[1])
    profiles = json.loads(Path("pins/pins.json").read_text())["boards"]
    report = dict(schema=1, simulation_only=True, hardware_approved=False, flashable=False, transmit_enabled=False,
                  cpu="Cortex-M4", abi="Thumb soft float", go_source=sys.argv[2], gcc=sys.argv[3],
                  unicorn=uc.__version__, api_sha256=digest(dest/"hn_m43_passive.h"),
                  boards={name: check_board(name, profiles[name], dest) for name in ("pcba", "r7")})
    (dest/"report.json").write_text(json.dumps(report, indent=2)+"\n")
    print("PASS M43 ARM. Two passive objects, native and Cortex-M4 observations match.")
