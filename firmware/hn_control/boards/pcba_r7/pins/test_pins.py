# SPDX-License-Identifier: Apache-2.0
"""Independent expected pin numbers and negative cases for offline receive profiles."""
import json
from pathlib import Path
import shutil
import subprocess

import pytest

import generate as pins


def spec(name):
    return json.loads((Path(__file__).parent/f"{name}.json").read_text())


def test_headers_and_current_firmware_agree(tmp_path):
    result = pins.generate(tmp_path)
    assert result["simulation_only"] is True and result["hardware_approved"] is False
    assert result == json.loads((tmp_path/"pins.json").read_text())
    before = {f.name: f.read_bytes() for f in tmp_path.iterdir()}
    assert set(before) == {"pcba.h", "r7.h", "pins.json"}
    for name, board, config, ports, tx, rx, de in [
        ("pcba", 0x81, 0x50434201, [2, 3, 4, 5], [2, 26, 42, 44], [3, 27, 43, 50], [1, 30, 15, 20]),
        ("r7", 0x82, 0x52370001, [4, 1, 3, 5], [42, 36, 26, 44], [43, 37, 27, 50], [15, 12, 30, 20]),
    ]:
        d = result["boards"][name]
        assert (d["board"], d["config"], d["uart_ids"]) == (board, config, ports)
        assert (d["tx"], d["rx"], d["de"]) == (tx, rx, de)
        assert (d["txen"], d["can_tx"], d["can_rx"], d["can_stb"]) == (18, 29, 28, 31)
        assert d["estop"] == d["contactor_open"] == 255
        assert (d["motor_voltage"], d["power_good"]) == ((0, 17) if name == "pcba" else (255, 255))
        assert d["revision"] == int(d["sha256"][:8], 16)
        text = before[name+".h"].decode()
        assert "#define HN_PIN_REAL_ALLOWED 0u" in text and "#define HN_PIN_RX_ONLY 1u" in text
    pins.generate(tmp_path)
    assert before == {f.name: f.read_bytes() for f in tmp_path.iterdir()}


@pytest.mark.parametrize("name", ["pcba", "r7"])
@pytest.mark.parametrize("damage", [
    "board", "swap", "missing", "reserved", "gpio", "collision", "uart", "order", "unexpected",
    "unverified", "can", "source", "unreviewed", "txen", "number", "null",
])
def test_unreviewed_configuration(name, damage):
    data = spec(name)
    a, b = data["uart"][:2]
    if damage == "board":
        data["board"] = "R7" if name == "pcba" else "PCBA"
    elif damage == "swap":
        a["tx"], a["rx"] = a["rx"], a["tx"]
    elif damage == "missing":
        data["uart"].pop()
    elif damage == "reserved":
        a["de"] = "PA11"
    elif damage == "gpio":
        a["rx"] = "PA16"
    elif damage == "collision":
        data["can"]["rx"] = b["de"]
    elif damage == "uart":
        b["port"] = a["port"]
    elif damage == "order":
        data["uart"].reverse()
    elif damage == "unexpected":
        data["hardware_approved"] = True
    elif damage == "unverified":
        data["observations"]["contactor_open"] = "PA9"
    elif damage == "can":
        data["can"]["port"] = "FDCAN1"
    elif damage == "source":
        data["source_blob"] = "0"*40
    elif damage == "unreviewed":
        a["rx"] = "PC6"
    elif damage == "txen":
        data["txen"] = b["rx"]
    elif damage == "number":
        a["rx"] = 1
    else:
        a["de"] = None
    with pytest.raises(ValueError):
        pins.descriptor(name, data)


def test_duplicate_key_never_overwrites_a_pin(tmp_path):
    (tmp_path/"pcba.json").write_text('{"txen":"PB2","txen":"PB2"}')
    with pytest.raises(ValueError, match="duplicate JSON key"):
        pins.generate(tmp_path/"out", tmp_path)
    assert not (tmp_path/"out").exists()


def test_changed_firmware_mapping_blocks_both_profiles(tmp_path, monkeypatch):
    # Modify only an independent copy of the memory-only host routing table.
    link = tmp_path/"link"
    shutil.copytree(pins.LINK/"include", link/"include")
    shutil.copytree(pins.LINK/"src", link/"src")
    mapping = link/"src/mapping.c"
    before = mapping.read_text()
    after = before.replace("LEG(UART4, 1), LEG(USART1, -1)", "LEG(USART1, 1), LEG(UART4, -1)")
    assert after != before
    mapping.write_text(after)
    monkeypatch.setattr(pins, "LINK", link)
    with pytest.raises(subprocess.CalledProcessError) as exc:
        pins.generate(tmp_path/"out")
    assert exc.value.returncode == 2
    assert not list((tmp_path/"out").iterdir())
