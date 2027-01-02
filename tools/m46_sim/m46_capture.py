# SPDX-License-Identifier: Apache-2.0
"""Independent GO → IF-12 → ARM64 observation checks in SIM fixture units."""
import binascii
import struct


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def extract(rows):
    """Discard old control traffic. Regroup the 4 concurrent RX lanes by slot."""
    data, replies = bytearray(), {}
    for row in rows:
        if row["op"] == "reply":
            slot, telegram = row["args"]
            require(row["ok"] and type(slot) is int and 0 <= slot < 12 and slot not in replies,
                    "missing or repeated axis")
            replies[slot] = bytes.fromhex(telegram)
        elif row["op"] == "report" and row["valid"]:
            require(len(replies) == 12 and row["confirmed"] == len(data)//192+1, "incomplete motor round")
            data.extend(b"".join(replies[i] for i in range(12)))
            replies.clear()
    require(data and not replies, "incomplete final round")
    return bytes(data)


def compare(raw, capture, rows):
    require(len(raw) == 192*len(rows) > 0 and len(capture) == 400*len(rows), "round count mismatch")
    for i, row in enumerate(rows):
        stamp = 100 + i*20
        require((row["seq"], row["mcu_ms"], row["rx_us"]) == (i+1, stamp, stamp*1000+900)
                and row["event"] == "COMPLETE" and row["valid"] is True and len(row["axes"]) == 12
                and (row["host_boot"], row["mcu_boot"], row["generation"]) == (123, 456, 1),
                "wrong receiver sample")
        for n in range(5):
            rx, can_id, size, flags, payload = struct.unpack_from("<QIB3s64s", capture, 400*i+80*n)
            require((rx, can_id, size, flags) ==
                    (stamp*1000+500+100*n, 0x12f+n if n else 0x110, 64, bytes(3)), "wrong CAN FD envelope")
            header = struct.pack("<4B5I2BI", 1, 0x21 if n else 0x20, 0x83, 1, 0x4c330001,
                                 123, 456, 1, i+1, max(n-1, 0), 0, stamp)
            crc = binascii.crc_hqx(struct.pack("<H", can_id)+payload[:62], 0xffff)
            require(payload[:30] == header and int.from_bytes(payload[-2:], "little") == crc, "invalid IF-12")
            if not n:
                require(payload[30:62] == bytes(32), "command or invented safety observation")
                continue
            require(payload[60:62] == b"\x07\x00", "incomplete feedback")
            for j, values in enumerate(struct.iter_unpack("<hhhhH", payload[30:60])):
                slot = 3*(n-1)+j
                require(tuple(row["axes"][slot]) == values, "MCU and Jetson differ")
                # The controller uses float32 and rounds to nearest signed IF-12 unit.
                # Compare independently in double precision, including sign and rotor zero.
                at = (12*i+slot)*16
                motor, tau, dq, q, temp, err = struct.unpack_from("<BhhibH", raw, at+2)
                sign = 1 if n % 2 else -1
                real = ((sign*q*6283.18/32768-(j+1))/6.33, sign*dq*6283.18/256/6.33, sign*tau*6330/256)
                require(raw[at:at+2] == b"\xfd\xee" and motor == 0x10+j and not err & 7
                        and values[3:] == (10*temp, 0) and all(abs(a-b) <= .501 for a, b in zip(real, values[:3])),
                        f"GO feedback differs at cycle {i+1}, slot {slot}")
