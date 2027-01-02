# SPDX-License-Identifier: Apache-2.0
"""Offline passive CAN FD and UART replay. No ROS node, device or bus driver."""
import argparse
import binascii
import gzip
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess

HERE = Path(__file__).resolve().parent
PROFILES = json.loads((HERE/"profiles.json").read_text())
LEGS = ("FL", "FR", "RL", "RR")
CAPTURES = Path("captures")


def check(ok, why):
    if not ok:
        raise ValueError(why)


def binding(board, leg, epoch=1, start=0):
    p = PROFILES[board]
    return " ".join(["SIM LISTEN_ONLY ISOLATED 0", p["board"], p["config"], "123 456 1", str(leg),
                     *p["ports"], "4000000 1000000", str(epoch), str(start)])


def event(kind, now, *args):
    return " ".join(map(str, [kind, now, *args]))


def fd(now, can_id, data, *, captured=None, epoch=1, dlc=15, flags=1):
    return event("FD", now, epoch, now if captured is None else captured, can_id, dlc, flags, data)


def dma(now, port, data, *, captured=None, epoch=1, error=0):
    return event("DMA", now, epoch, now if captured is None else captured, port, error, data)


def run(name, header, events, *, reject=False):
    """One process with no inherited bus handle. Only typed diagnostics may leave it."""
    raw = ("\n".join([header, *events])+"\n").encode()
    path = CAPTURES/(name+".rx")
    path.write_bytes(raw)
    results = []
    for exe, source in (("native/bench_rx", raw), ("sanitized/bench_rx", path.read_bytes())):
        result = subprocess.run([exe], input=source, capture_output=True, timeout=40)
        check(result.returncode == (2 if reject else 0), (name, exe, result.stderr[:300]))
        check(result.stderr.startswith(b"Rejected passive SIM input: ") if reject else not result.stderr,
              (name, "unexpected diagnostic", result.stderr[:300]))
        results.append((result.stdout, result.stderr))
    check(results[0] == results[1], (name, "sanitized replay differs"))
    output, error = results[0]
    path.with_suffix(".diag").write_bytes(output+error)
    rows = [line.split() for line in output.decode("ascii").splitlines()]
    check(len(rows) == (0 if reject else len(events)), (name, "unexpected output count"))
    for request, row in zip(events, rows):
        op = request.split()[0]
        check(row and row[0] == ("SNAP" if op == "LOST" else op) and
              len(row) == {"SNAP": 32, "DMA": 9, "FD": 2}[row[0]], (name, "non-diagnostic output", row))
    return rows


def message(board, kind, *, part=0, seq=1, clock=1000, generation=1, boot=456, alarm=False):
    p = PROFILES[board]
    can_id = {0x20: 0x110, 0x21: 0x130+part, 0x12: 0x100, 0x10: 0x080, 0x11: 0x120+part}[kind]
    header = struct.pack("<4B5I2B", 1, kind, int(p["board"], 16), 1, int(p["config"], 16), 123, boot,
                         generation, seq, part, 0xa5 if kind == 0x11 else 0)
    if kind == 0x20:
        payload = struct.pack("<3I4HIB", clock, int(alarm), 0, 1, int(alarm), 0, 0, 0x10 if alarm else 0, 0)
    elif kind == 0x21:
        payload = struct.pack("<I", clock) + struct.pack("<4hH", 225, 0, 0, 300, 0)*3 + b"\x07"
    else:
        payload = struct.pack("<I", clock) if kind == 0x11 else b""
    body = header+payload.ljust(36, b"\0")
    crc = binascii.crc_hqx(struct.pack("<H", can_id)+body, 0xffff)
    return can_id, (body+struct.pack("<H", crc)).hex()


def reply(motor=0, error=0):
    data = struct.pack("<3BhhiBH", 0xfd, 0xee, motor, 0, 0, 0, 30, error)
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return (data+struct.pack("<H", crc)).hex()


def corrupted(data):
    return data[:-2]+f"{int(data[-2:], 16)^1:02x}"


def cases(board, leg):
    label = board+"-"+LEGS[leg]
    header = binding(board, leg)
    ports = PROFILES[board]["ports"]
    port = ports[leg]
    other = ports[(leg+1) % 4]
    status = message(board, 0x20)
    fb = message(board, 0x21, part=leg)
    # Every input timestamp is in microseconds, including clock reversals.
    events = [fd(1000, *status), fd(1000, *fb), "SNAP 1000", "SNAP 120999", "SNAP 121000",
              "SNAP 301000", fd(302000, *message(board, 0x20, seq=2, clock=1301)), "SNAP 302000"]
    r = run(label+"-expiry", header, events)
    check(r[:2] == [["FD","1"]]*2 and r[2][1:4] == ["CONNECTED","VALID","STOPPED"] and
          r[2][9:14] == ["1","false","-","-","-"] and r[3][3] == "STOPPED" and
          r[4][2:4] == ["STALE","UNKNOWN"] and r[4][14:16] == ["STALE","-"] and
          r[5][1] == "LOST" and r[6][1] == "0" and r[7][1] == "LOST", (label, "freshness"))
    denied = [fd(1000, *status, flags=f) for f in (0, 3, 5)]
    denied.extend([fd(1000, *status, dlc=14), fd(1000, status[0], status[1][:-2]),
                   fd(1000, status[0], corrupted(status[1])), fd(1000, *status, captured=1001),
                   fd(1000, *message(board, 0x20, generation=2)), fd(1000, *message(board, 0x20, boot=457)),
                   fd(1000, *message("PCBA" if board == "R7" else "R7", 0x20)),
                   fd(1000, *message(board, 0x21, part=(leg+1) % 4)), fd(1000, *fb)])
    denied.extend(fd(1000, *message(board, kind)) for kind in (0x10, 0x11, 0x12))
    denied.append(fd(121000, *status, captured=1000))
    r = run(label+"-fd", header, denied+[fd(122000, *message(board, 0x20, alarm=True)),
            "SNAP 122000", "LOST 123000", fd(124000, *status), "SNAP 125000"])
    check(all(x == ["FD","0"] for x in r[:-5]) and r[-5] == ["FD","1"] and
          r[-4][5:8] == ["true","true","16"] and r[-3][4] == "true" and
          r[-2][1] == "0" and r[-1][3:5] == ["UNKNOWN","true"], (label, "FD envelope"))
    # Start a new process and deliberately offer both delayed and re-labelled callbacks.
    new = binding(board, leg, epoch=2, start=10000)
    r = run(label+"-restart", new, ["SNAP 10000", fd(11000, *status), fd(11000, *status, epoch=2, captured=9999),
            dma(11000, port, reply()), dma(11000, port, reply(), epoch=2, captured=9999),
            fd(12000, *fb, epoch=2), fd(13000, *status, epoch=2), "SNAP 13000",
            fd(14000, *fb, epoch=2), "SNAP 14000", "SNAP 13999", "SNAP 15000"])
    check(r[0][1:4] == ["WAITING","UNAVAILABLE","UNKNOWN"] and r[0][8] == "2" and
          [row[1] for row in r[1:7]] == list("000001") and r[7][3] == "UNKNOWN" and
          r[8][1] == "1" and r[9][3] == "STOPPED" and all(x[3:5] == ["UNKNOWN","true"] for x in r[-2:]),
          (label, "restart or clock reversal"))
    d = [dma(1000+i, port, reply(i)) for i in range(3)]
    d.extend([dma(1002, port, reply(2)), dma(1003, other, reply()), dma(1004, port, corrupted(reply())),
              dma(1005, port, reply()[:-2]), dma(1006, port, reply(3)), dma(1007, port, reply(), captured=1008),
              dma(121008, port, reply(), captured=1008), dma(121009, port, reply(1, 5)),
              dma(121010, port, reply(), error=1), dma(121011, port, reply())])
    r = run(label+"-uart", header, d)
    check([x[1] for x in r] == list("1110000000100") and r[-3][-1] == "5" and
          [int(x[2]) for x in r[:3]] == list(range(3*leg, 3*leg+3)), (label, "DMA route or error"))
    r = run(label+"-bus-off", header, [fd(1000, *status), fd(1000, *fb),
            fd(2000, *status, flags=9), "SNAP 2000", fd(3000, *status)])
    check(r[2][1] == "0" and r[3][1:5] == ["LOST","STALE","UNKNOWN","true"] and r[4][1] == "0",
          (label, "bus loss"))
    for key, alt in (("reboot", {"boot": 457}), ("generation", {"generation": 2})):
        r = run(label+"-"+key, header, [fd(1000, *status), fd(1000, *fb),
                fd(2000, *message(board, 0x20, **alt)), "SNAP 2000", fd(3000, *status)])
        check(r[2][1] == "0" and r[3][1:5] == ["LOST","STALE","UNKNOWN","true"] and r[4][1] == "0",
              (label, "old observation survived session change"))
    return dict(board=board, leg=LEGS[leg], port=port, rejected_fd=len(denied), expiry=True, mcu_reboot=True,
                restart=True, bus_off=True, dma=True)


def misconfiguration(board):
    profile = binding(board, 0).split()
    mutations = {0: "REAL", 1: "ACTIVE", 2: "CONNECTED", 3: "1", 4: "99", 5: "0", 6: "0",
                 7: "0", 8: "0", 9: "4", 10: profile[11], 11: profile[10], 12: "CAN",
                 13: profile[10], 14: "115200", 15: "0", 16: "0"}
    for i, value in mutations.items():
        modified = profile.copy()
        modified[i] = value
        run(f"{board}-invalid-{i}", " ".join(modified), ["SNAP 1000"], reject=True)
    return len(mutations)


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def tx_count(pattern):
    # The service has only stdin/out. Validate *all* output records in run(),
    # including the number, channel and shape of diagnostic responses.
    return sum(line.startswith(b"TX ") for path in CAPTURES.glob(pattern)
               for line in path.read_bytes().splitlines())


def recorded(path):
    """Fan one saved STATUS out to four independent, single-leg M4 observers."""
    events = [[] for _ in LEGS]
    reports = replies = 0
    boot = False
    group = set()
    with gzip.open(path, "rt") as stream:
        for line in stream:
            r = json.loads(line)
            at = r["us"]
            if r["op"] == "reply":
                slot, data = r["args"]
                check(slot not in group and 0 <= slot < 12 and r["ok"], "invalid GO input")
                group.add(slot)
                leg = slot // 3
                events[leg].append(dma(at, PROFILES["R7"]["ports"][leg], data))
                replies += 1
            elif r["op"] == "report":
                check(r["ok"] and len(r["if12"]) == 5, "report count")
                if not r["valid"]:
                    check(not boot and not group and not reports, "invalid report during run")
                    boot = True
                    continue
                check(boot and len(group) == 12, "incomplete recorded feedback")
                group.clear()
                reports += 1
                for leg in range(4):
                    events[leg] += [fd(at, 0x110, r["if12"][0]), fd(at, 0x130+leg, r["if12"][leg+1]),
                                    event("SNAP", at)]
    check(reports and not group and replies == 12*reports, "incomplete input recording")
    matched = 0
    for leg, inputs in enumerate(events):
        out = run("recorded-R7-"+LEGS[leg], binding("R7", leg), inputs)
        for i in range(0, len(out), 6):
            *samples, status, joints, snap = out[i:i+6]
            check(status == joints == ["FD","1"] and snap[1:3] == ["CONNECTED","VALID"] and
                  snap[4:8] == ["false","true","false","0"], "recorded FD frame or missing activity alert")
            for j, sample in enumerate(samples):
                axis = snap[14+6*j:20+6*j]
                check(sample[:4] == ["DMA","1",str(leg*3+j),"1"] and axis[0] == "VALID",
                      "wrong recorded UART slot or operating mode")
                values = [round(float(v)*scale) for v, scale in zip(axis[1:], (1000,1000,1000,10,1))]
                check(list(map(int, sample[4:])) == values, ("GO / IF-12 mismatch", leg, i, sample, axis))
                matched += 1
    check(matched == replies, "unmatched GO sample")
    return dict(board="R7", source_sha256=sha(path), reports=reports, go_replies=replies, if12_frames=5*reports,
                matched_axes=matched, tx_frames=tx_count("recorded-*.diag"), replay_matched=True, observed_prior_commands=True)


def symbols():
    blocked = re.compile(r"\b(?:hn_encode|hn_motor_encode|go_m8010_encode|hn_uart_start|hn_fdcan_stage|"
                         r"hn_fdcan_deliver|hn_board_arm|hn_apply|hn_receive|encode_command|"
                         r"socket|connect|ioctl|send|sendto|sendmsg|open|openat|fopen)\b")
    for target in ("native", "sanitized", "arm"):
        names = (Path(target)/"symbols.txt").read_text()
        check(all(symbol in names for symbol in ("hn_bench_dma", "hn_bench_open", "hn_motor_decode")),
              "missing STM32 receive path")
        if target == "arm":
            check(not re.search(r" U (?:hn_|go_)", names), "missing MCU dependency")
        else:
            check("BenchRx::ingest" in names and "hn_decode" in names, "missing Jetson receive path")
        check(not blocked.search(names), (target, "unexpected link to output or transport"))


def main(bus):
    check(list(PROFILES) == ["PCBA", "R7"], "missing board profiles")
    symbols()
    CAPTURES.mkdir()
    rejected = sum(misconfiguration(board) for board in PROFILES)
    cases_run = [cases(board, leg) for board in PROFILES for leg in range(4)]
    previous = recorded(bus) if bus else None
    captures = sorted(CAPTURES.iterdir())
    hashes = {str(p):sha(p) for p in captures}
    Path("captures.sha256").write_text("".join(f"{digest}  {name}\n" for name, digest in hashes.items()))
    transmissions = tx_count("*.diag")
    check(transmissions == 0, "unexpected transmission")
    summary = dict(simulation_only=True, passed=True, hardware_approved=False, drive_enabled=False,
                   tx_frames=transmissions, output_symbols_absent=True,
                   arm_compile=True, arm_object_sha256=sha(Path("arm/passive.o")), replay_matched=True,
                   profile_sha256=sha(HERE/"profiles.json"), boards=list(PROFILES), cases=cases_run,
                   rejected_configs=rejected, recorded=previous, captures_sha256=sha(Path("captures.sha256")),
                   captures=len(captures)//2, interface="44c6847207db06d232d8eee19bccab473123f815")
    Path("bench.json").write_text(json.dumps(summary, indent=2, allow_nan=False)+"\n")
    print("PASS M34 receive-only SIM", len(cases_run), "bindings,", rejected, "rejected configurations,",
          previous["matched_axes"] if previous else 0, "paired recorded axis samples, 0 bus transmissions")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--bus", type=Path)
    main(cli.parse_args().bus)
