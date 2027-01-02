# SPDX-License-Identifier: Apache-2.0
"""Cross-check the L3 profile against the pinned circuit and independent C mapping."""
import json
import shutil
import subprocess

import pytest

from . import generate as pins


def test_stable_observer_contract(tmp_path):
    d = pins.generate(tmp_path)
    assert (d["board"], d["config"], d["revision"]) == (0x83, 0x4c330001, 0x940e998b)
    assert d["rx_only"] and d["simulation_only"] and not d["drive_enabled"] and not d["hardware_approved"]
    assert d["legs"] == ["FL", "FR", "RL", "RR"] and not d["assignment_verified"]
    assert d["uart_ids"] == [4, 1, 3, 5] and d["txen"] == 18
    assert (d["rx"], d["tx"], d["de"]) == ([43, 37, 27, 50], [42, 36, 26, 44], [15, 12, 30, 20])
    assert [d[k] for k in ("estop_aux", "dock_present", "charge_active", "charge_healthy")] == [11, 1, 21, 22]
    assert all(d[k] == 255 for k in ("estop", "contactor_open", "motor_voltage", "power_good", "run"))
    assert d["prerequisites"] == {"PB2": "SWD_ONLY", "PA1": "PWR_CLOCK_AND_UCPD1_DBDIS", "PA5": "SB6_OPEN"}
    assert len(set(d["gpio"].values())) == len(d["gpio"]) == 40
    assert all(d["gpio"][key] == pin for key, pin in {
        "IMU_SCK": "PA5", "IMU_MISO": "PA6", "IMU_MOSI": "PA7", "LIDAR_SYNC_MCU": "PA0",
        "TOF_SCL": "PA9", "TOF_SDA": "PA8", "INA_SCL": "PC8", "INA_SDA": "PC9"}.items())
    assert subprocess.check_output(["git", "rev-parse", d["source_commit"]+":"+d["source"]],
                                   cwd=pins.ROOT, text=True).strip() == d["source_blob"]
    assert json.loads((tmp_path/"l3.json").read_bytes()) == d
    first = {p.name: p.read_bytes() for p in tmp_path.iterdir()}
    assert set(first) == {"l3.json", "l3_pins.h"}
    pins.generate(tmp_path)
    assert first == {p.name: p.read_bytes() for p in tmp_path.iterdir()}


@pytest.mark.parametrize("ref,pad,change", [
    ("J2", 2, "EXT_INTLK_RET"), ("U1", 13, "NRST"), ("Q3", 3, "NRST_INV_n"),
    ("U2", 19, "GND"), ("U3", 8, "MCU_RX2"), ("U7", 3, "DE1"),
    ("R65", 2, "MCU_3V3"), ("J7", 1, "RS485_B1"), ("J13", 4, "CAN_TX"),
    ("J16", 3, "IMU_MOSI_J16"), ("J24", 4, "CHG_HEALTHY_EXT"), ("J25", 2, "DOCK_PRESENT_EXT"),
    ("R53", 1, "GND"), ("R71", 2, "IMU_MOSI"), ("J19", 4, "INA_SDA"), ("R42", 2, "MCU_RX1"),
    ("R62", 2, "EXT_INTLK_RET"), ("J11", 13, "MCU_TX_EN"), ("J12", 12, "MCU_DE3"),
])
def test_net_path_failures_are_rejected_before_fingerprinting(ref, pad, change):
    design = json.loads(pins.source())
    component = next(c for c in design["components"] if c["ref"] == ref)
    component["pins"][str(pad)] = change
    with pytest.raises(ValueError):
        pins.wiring(design)


@pytest.mark.parametrize("damage", ["duplicate", "unreviewed", "revision", "onboard"])
def test_invalid_netlist_produces_no_artifacts(tmp_path, monkeypatch, damage):
    raw = pins.source()
    bad = {"duplicate": b'{"schema":1,'+raw[1:], "unreviewed": raw+b" ",
           "revision": raw.replace(b'"L3"', b'"R7"'), "onboard": raw.replace(b'"onboard"', b'"external"')}
    monkeypatch.setattr(pins, "source", lambda: bad[damage])
    with pytest.raises(ValueError):
        pins.generate(tmp_path)
    assert not list(tmp_path.iterdir())


def test_competing_profile_cannot_compile(tmp_path):
    pins.generate(tmp_path)
    for flags in ([], ["-DHN_L3_OBSERVER", "-DHN_PIN_BOARD=0x82"]):
        proc = subprocess.run(["cc", "-std=c11", *flags, "-I", pins.LINK/"include", "-x", "c",
                               "-fsyntax-only", tmp_path/"l3_pins.h"], capture_output=True)
        assert proc.returncode and b"select only the isolated L3 observer" in proc.stderr


def test_c_route_changes_block_publication(tmp_path, monkeypatch):
    link = tmp_path/"link"
    shutil.copytree(pins.LINK/"include", link/"include")
    (link/"src").mkdir()
    source = (pins.LINK/"src/mapping.c").read_text()
    (link/"src/mapping.c").write_text(source.replace("LEG(UART4, 1), LEG(USART1, -1)",
                                                     "LEG(USART1, 1), LEG(UART4, -1)"))
    monkeypatch.setattr(pins, "LINK", link)
    with pytest.raises(subprocess.CalledProcessError) as exc:
        pins.generate(tmp_path/"out")
    assert exc.value.returncode == 2 and not list((tmp_path/"out").iterdir())
