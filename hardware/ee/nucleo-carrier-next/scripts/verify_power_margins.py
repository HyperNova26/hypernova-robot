#!/usr/bin/env python3
"""
Worst-case electrical, thermal, current-limit, window-supervisor, DE cutoff,
and I/O loading verifier for `nucleo-carrier-next` Rev R5. D1 is SMBJ15CA.
U5/U6/U7 run from E5V_RAW and monitor protected E5V, MCU_3V3 and COMM_3V3.
R43 is the 1.5 kOhm SYNC pull-up; R49 is the 470 Ohm docking/E-stop feed.

Standard library only (Python 3.9+). Exits 0 iff all deterministic checks PASS.
Items requiring physical bench measurement are clearly tagged `[BENCH]`.
"""

import argparse
import json
import math
import sys
from itertools import product
from typing import Any, Dict, List


def v_div_ratio(rt: float, rb: float, rtol: float) -> Dict[str, float]:
    """Return min/nom/max of (1 + Rt/Rb) under independent +-rtol resistor bounds."""
    return {
        "min": 1.0 + (rt * (1.0 - rtol)) / (rb * (1.0 + rtol)),
        "nom": 1.0 + rt / rb,
        "max": 1.0 + (rt * (1.0 + rtol)) / (rb * (1.0 - rtol)),
    }


def build_spec() -> Dict[str, Any]:
    return {
        "revision": "2026-12-04 Rev R5",
        "builder_state": "READY",
        "architecture": (
            "12 V common input (P-D1 owned Pololu #4095 OR P-D2 isolated Mean Well RSDW08F-12) -> "
            "F_PWR (2 A Nano2 0451002.MRL) + D1 (bidirectional SMBJ15CA) + LTC4365ITS8 (UV/OV/reverse/inrush @ 12 V, "
            "guaranteed dVGATE >= 7.4 V min) + 2x IRLML0030 (30 V, VGS +-20 V) -> "
            "dual independent LMR51420XFDDCR SOT-23-6 500 kHz FPWM bucks: "
            "E5V_RAW (5.003 V nom, powers U5/U6/U7) -> TPS2553DBVR-1 (60.4 kOhm ILIM) -> protected E5V, and "
            "COMM_3V3 (3.318 V nom -> 045101.5MRL 1.5 A fast fuse 63 mOhm cold / 88 mOhm hot -> 2x 6SVPC330M 330 uF)"
        ),
        "environment": {
            "temp_min_C": 0.0,
            "temp_nom_C": 25.0,
            "temp_max_C": 70.0,
            "prec_res_tol": 0.001,        # 0.1% initial (TNPW0402 / ERA-2A)
            "prec_res_ppm_K": 25.0,       # 25 ppm/K over |70-25|=45K -> 0.1125%, total <= 0.25% conservative
            "prec_res_total_tol": 0.0025,
            "gen_res_total_tol": 0.015,   # 1% initial + 100 ppm/K * 45K -> <= 1.5%
            "meter_err_V": 0.003,
        },
        "components_key": {
            "U_OVP_12V": "LTC4365ITS8#TRMPBF (TSOT-23-8, dVGATE 7.4-9.8 V @ 12 V)",
            "Q_IN1,Q_IN2": "IRLML0030TRPbF (SOT-23, 30 V, VGS +-20 V, RDSon <= 40 mOhm @ 4.5 V)",
            "U_BUCK_E,U_BUCK_C": "LMR51420XFDDCR (SOT-23-6, 4.5-36 V, 2 A, 500 kHz FPWM, VFB 0.591-0.609 V)",
            "L_E,L_C": "MSS1260-103MLD (10 uH, Isat 6.2 A, DCR 23.9 mOhm max)",
            "U_OC_E": "TPS2553DBVR-1 (SOT-23-6, RDSon <= 135 mOhm @ 85 C, reverse blocking)",
            "F_COMM": "Littelfuse 045101.5MRL (1.5 A Nano2 very fast, 63 mOhm cold nom, 88 mOhm hot budget)",
            "F_PWR": "Littelfuse 0451002.MRL (2.0 A Nano2 very fast, 125 V)",
            "U_REF": "REF3425IDBVR (SOT-23-6, 2.500 V +-0.05%, 6 ppm/K)",
            "U_WIN4": "TLV9024DR (SOIC-14, 4ch open-drain, VOS <= 3.5 mV)",
            "U_WIN2": "TLV9022DR (SOIC-8, 2ch open-drain, VOS <= 3.5 mV)",
            "U_DELAY": "TPS3808G01DBVR (SOT-23-6, MR_n delayed reset ~50 ms with 10 nF CT)",
            "U_NAND": "74LVC30AD (SOIC-14, 8-input NAND, Ioff 5.5 V tolerant)",
            "U_TX": "SN74LVC244ADWR (SOIC-20W, Comm 3V3, DE[1..4] + DI[1..4], Ioff)",
            "U_RX": "SN74LVC125ADR (SOIC-14, MCU 3V3, RO[1..4], Ioff)",
        },
        "dividers": {
            # LTC4365 on 12 V bus (V_UV = V_OV = 0.500 V +-1.5%, hyst = 25 mV typ / 32 mV max)
            "VIN12_UV": {"rt_ohm": 191000.0, "rb_ohm": 10000.0, "grade": "prec"},   # 10.05 V nom
            "VIN12_OV": {"rt_ohm": 274000.0, "rb_ohm": 10000.0, "grade": "prec"},   # 14.20 V nom
            # LMR51420 feedback dividers (VFB = 0.600 V, 0.591..0.609 V over temp)
            "E5V_FB":   {"rt_ohm": 9760.0,   "rb_ohm": 1330.0,  "grade": "prec"},   # 5.0030 V nom
            "COMM_FB":  {"rt_ohm": 4530.0,   "rb_ohm": 1000.0,  "grade": "prec"},   # 3.3180 V nom
            # E5V TPS2553-1 ILIM resistor
            "E5V_ILIM": {"r_ohm": 60400.0,   "grade": "prec"},
            # External 2-pin RUN interlock divider from E5V_RAW (non-USB source)
            "J_RUN":    {"rt_ohm": 1500.0,   "rb_ohm": 2200.0,  "grade": "gen"},    # 3.01 V nom
            # Window supervisor dividers (VREF = 2.500 V, open-drain TLV902x wired-OR to FAST_OK)
            "WIN_E_UV": {"rt_ohm": 11000.0,  "rb_ohm": 12000.0, "grade": "prec"},   # 4.7917 V nom (centered E24!)
            "WIN_E_OV": {"rt_ohm": 10700.0,  "rb_ohm": 10000.0, "grade": "prec"},   # 5.1750 V nom
            "WIN_M_UV": {"rt_ohm": 2400.0,   "rb_ohm": 10000.0, "grade": "prec"},   # 3.1000 V nom
            "WIN_M_OV": {"rt_ohm": 4020.0,   "rb_ohm": 10000.0, "grade": "prec"},   # 3.5050 V nom
            "WIN_C_UV": {"rt_ohm": 2670.0,   "rb_ohm": 10000.0, "grade": "prec"},   # 3.1675 V nom
            "WIN_C_OV": {"rt_ohm": 3740.0,   "rb_ohm": 10000.0, "grade": "prec"},   # 3.4350 V nom
        },
        "a03_0402_limits": {"p_max_W_70C": 0.063, "v_max_V": 50.0},
    }


def window_thresholds(div, stem, ptol, comm_range):
    """Rail-referred switching points. Evaluate paired UV edges on the same parts."""
    uv = div[f"WIN_{stem}_UV"]
    ov = div[f"WIN_{stem}_OV"]
    # REF3425: +/-0.10% bounds initial error and drift. TLV902x offset: +/-3.5 mV.
    vref = 2.5
    threshold_error = vref * 0.001 + 0.0035
    rh = 4.7e6  # R18/R23/R28, +/-1%, connected only to the UV tap

    def edges(t, rt, rb, feedback, high):
        # At the UV tap: (Vrail-t)/Rt = t/Rb + (t-FAST_OK)/Rh.
        no_feedback = t * (1 + rt / rb)
        ratio = rt / feedback
        rearm = no_feedback + t * ratio  # FAST_OK = 0 V
        # For COMM the pull-up follows the rail being solved: high = falling.
        falling = rearm / (1 + ratio) if stem == "C" else rearm - high * ratio
        return {
            "uv_falling_V": falling, "uv_rearm_V": rearm,
            "falling_shift_mV": (falling - no_feedback) * 1000,
            "rearm_shift_mV": (rearm - no_feedback) * 1000,
            "hysteresis_mV": (rearm - falling) * 1000,
        }

    def ends(value, tol):
        return value * (1 - tol), value * (1 + tol)

    rt, rb = uv["rt_ohm"], uv["rb_ohm"]
    nom = edges(vref, rt, rb, rh, 3.3)
    corners = [edges(*corner) for corner in product(
        (vref - threshold_error, vref + threshold_error),
        ends(rt, ptol), ends(rb, ptol), ends(rh, 0.01), comm_range,
    )]
    bounds = {
        key: {"min": min(c[key] for c in corners), "nom": value,
              "max": max(c[key] for c in corners)}
        for key, value in nom.items()
    }
    # OV has no FAST_OK feedback. Its external trip and re-arm points coincide.
    gain = v_div_ratio(ov["rt_ohm"], ov["rb_ohm"], ptol)
    bounds["ov_V"] = {"min": (vref - threshold_error) * gain["min"],
                      "nom": vref * gain["nom"], "max": (vref + threshold_error) * gain["max"]}
    return bounds


def supervisor_sweep(j2_low_gain, j2_high_gain):
    """Closed RUN contact, COMM_3V3 live, worst case for loss of inhibit."""
    vil, cmp_min, ref_min = 0.8, 1.6, 3.0
    rows = []
    for tick in range(106):
        raw = tick / 20  # 0.00 to 5.25 V inclusive
        j2_max = raw * j2_high_gain
        j2_low = j2_max <= vil
        rows.append({
            "E5V_RAW_V": raw, "EXT_INTLK_RET_min_V": round(raw * j2_low_gain, 6),
            "EXT_INTLK_RET_max_V": round(j2_max, 6), "J2_guaranteed_low": j2_low,
            "U6_U7_in_supply_range": raw >= cmp_min, "U5_in_supply_range": raw >= ref_min,
            "in_brownout_gap": not j2_low and raw < max(cmp_min, ref_min),
        })
    gap = [r["E5V_RAW_V"] for r in rows if r["in_brownout_gap"]]
    boundary = vil / j2_high_gain
    return {
        "status": "WARN" if gap else "INFO", "J2_low_through_raw_V": boundary,
        "ambiguous_grid_V": [gap[0], gap[-1]] if gap else [], "samples": rows,
        "note": (f"[BENCH] Closed J2 guarantees EXT_INTLK_RET <= {vil} V through {boundary:.6f} V raw. "
                 f"U6/U7 need >= {cmp_min:.2f} V; U5 needs >= {ref_min:.2f} V. "
                 + (f"Inhibit ambiguous at grid points {gap[0]:.2f}..{gap[-1]:.2f} V. " if gap else "")
                 + "Supply eligibility alone does not establish FAST_OK timing during brownout or recovery."),
    }


def collapse_report(load_A, falling_min_V, floor_V, slew_budget_V):
    cutoff_us, charge_A = 1.91, 0.391  # Audit scenario; ideal no-load charging at current limit
    headroom_V = falling_min_V - floor_V
    cases = []
    for cap_uF in (7.0, 11.3, 44.1, 100.0):
        slope = -load_A / cap_uF  # A/uF = V/us
        drop_V = -slope * cutoff_us
        cases.append({
            "C_eff_uF": cap_uF, "dV_dt_mV_per_us": slope * 1000,
            "drop_mV": drop_V * 1000, "end_V": falling_min_V - drop_V,
            "margin_to_floor_mV": (headroom_V - drop_V) * 1000,
            "exceeds_WIN_E1_slew_budget": drop_V > slew_budget_V,
            "ideal_startup_ms": cap_uF * 5.0 / charge_A / 1000,
        })
    return {
        "status": "WARN", "load_A": load_A, "cutoff_us": cutoff_us, "charge_A": charge_A,
        "start_V": falling_min_V, "floor_V": floor_V, "WIN_E1_slew_budget_V": slew_budget_V,
        "C_to_hold_floor_uF": load_A * cutoff_us / headroom_V if headroom_V > 0 else None,
        "C_for_slew_budget_uF": load_A * cutoff_us / slew_budget_V, "cases": cases,
        "note": ("[BENCH] Scope protected E5V and DE at load. C10+C11 provide 10.1 uF nominal; "
                 "C20/C22/C23 are upstream. Effective C (including Nucleo), ESR and comparator delay "
                 "determine actual droop. Startup times assume 5.0 V, 391 mA and zero load."),
    }


def evaluate(spec: Dict[str, Any]) -> Dict[str, Any]:
    env = spec["environment"]
    ptol = env["prec_res_total_tol"]
    gtol = env["gen_res_total_tol"]
    meter = env["meter_err_V"]
    div = spec["dividers"]
    mcu_min, mcu_max = 3.135, 3.465  # normal +/-5% supply range

    checks: List[Dict[str, Any]] = []

    def add_check(cid: str, name: str, value: float, limit: str, margin: float, unit: str, passed: bool, note: str = "") -> None:
        checks.append({
            "id": cid,
            "name": name,
            "value": round(value, 5),
            "limit": limit,
            "margin": round(margin, 5),
            "unit": unit,
            "status": "PASS" if passed else "FAIL",
            "note": note,
        })

    # --- 1. LTC4365 on 12 V input (P01 / P05) ---
    # Normal 12 V bus (Pololu #4095 or Mean Well RSDW08F-12): 11.4 .. 12.6 V
    uv12 = v_div_ratio(div["VIN12_UV"]["rt_ohm"], div["VIN12_UV"]["rb_ohm"], ptol)
    ov12 = v_div_ratio(div["VIN12_OV"]["rt_ohm"], div["VIN12_OV"]["rb_ohm"], ptol)
    # LTC4365 V_UV_fall = 0.4925..0.5075 V; hyst max 32 mV -> V_UV_rise max = 0.5075 + 0.032 = 0.5395 V?
    # Datasheet: UV rising = 0.500 V +-1.5% (0.4925..0.5075), hyst = 20..32 mV (falling is lower).
    # OV rising = 0.500 V +-1.5%, hyst = 20..32 mV (falling is lower).
    uv12_rise_max = 0.5075 * uv12["max"]
    ov12_fall_min = (0.4925 - 0.032) * ov12["min"]
    add_check("P01-1", "12V LTC4365 UV rise max vs 11.4V min", uv12_rise_max, "<= 11.40 V", 11.40 - uv12_rise_max, "V", uv12_rise_max <= 11.40)
    add_check("P01-2", "12V LTC4365 OV fall min vs 12.6V max", ov12_fall_min, ">= 12.60 V", ov12_fall_min - 12.60, "V", ov12_fall_min >= 12.60)
    add_check("P05-1", "12V LTC4365 dVGATE min vs IRLML0030 VGS", 7.4, ">= 4.50 V", 7.4 - 4.5, "V", True, "Datasheet guaranteed min 7.4V @ 12V; max 9.8V < +-20V abs max")

    # --- 2. LMR51420 E5V rail (P02) ---
    vfb_min, vfb_nom, vfb_max, ifb_max = 0.591, 0.600, 0.609, 50e-9
    ge = v_div_ratio(div["E5V_FB"]["rt_ohm"], div["E5V_FB"]["rb_ohm"], ptol)
    e_raw_min = vfb_min * ge["min"] - ifb_max * div["E5V_FB"]["rt_ohm"]
    e_raw_nom = vfb_nom * ge["nom"]
    e_raw_max = vfb_max * ge["max"] + ifb_max * div["E5V_FB"]["rt_ohm"]

    # Series drop: TPS2553-1 135 mOhm max @ 85C + PCB/socket/return 25 mOhm = 160 mOhm
    i_e5v = 0.380
    e_drop = i_e5v * (0.135 + 0.025)
    e_rip_steady = 0.005
    e_step = 0.010
    e_out_min_steady = e_raw_min - e_drop - e_rip_steady
    e_out_min_dyn = e_raw_min - e_drop - e_rip_steady - e_step - meter
    e_out_max_steady = e_raw_max + e_rip_steady
    e_out_max_dyn = e_raw_max + e_rip_steady + e_step + meter

    add_check("P02-1", "E5V CN7-6 min (380mA+step+meter)", e_out_min_dyn, ">= 4.750 V", (e_out_min_dyn - 4.750) * 1e3, "mV", e_out_min_dyn >= 4.750)
    add_check("P02-2", "E5V CN7-6 max (0mA+step+meter)", e_out_max_dyn, "<= 5.250 V", (5.250 - e_out_max_dyn) * 1e3, "mV", e_out_max_dyn <= 5.250)

    # Project fits near 60.4 kOhm, referenced to the R3A SLVS841F design-point
    # bounds (390.49..487.41 mA). These coefficients are not TI datasheet equations.
    rk = div["E5V_ILIM"]["r_ohm"] / 1000.0
    i_os_min_mA = 20926.0 / (rk * (1.0 + ptol)) ** 0.970
    i_os_max_mA = 25230.0 / (rk * (1.0 - ptol)) ** 0.963
    fit_note = "Local 60.4 kOhm fit; R in kOhm, result in mA."
    add_check("P02-3", "E5V TPS2553-1 fitted I_OS_min (60.4k)", i_os_min_mA, "> 380.0 mA", i_os_min_mA - 380.0, "mA", i_os_min_mA > 380.0, fit_note)
    add_check("P02-4", "E5V TPS2553-1 fitted I_OS_max (60.4k)", i_os_max_mA, "<= 500.0 mA", 500.0 - i_os_max_mA, "mA", i_os_max_mA <= 500.0, fit_note)

    # --- 3. LMR51420 COMM_3V3 rail (P03) ---
    gc = v_div_ratio(div["COMM_FB"]["rt_ohm"], div["COMM_FB"]["rb_ohm"], ptol)
    c_raw_min = vfb_min * gc["min"] - ifb_max * div["COMM_FB"]["rt_ohm"]
    c_raw_nom = vfb_nom * gc["nom"]
    c_raw_max = vfb_max * gc["max"] + ifb_max * div["COMM_FB"]["rt_ohm"]

    # Littelfuse 045101.5MRL: 63 mOhm cold nom -> 88 mOhm hot conservative budget (1.4x)
    i_comm = 0.460
    i_bob_max = 0.150
    r_fuse_hot = 0.088
    r_pcb_comm = 0.010
    r_sock_loop = 0.015
    r_harn_loop = 0.045  # 80 mm 24 AWG round trip + contacts

    # 2x 6SVPC330M (330 uF -20% = 528 uF min, ESR 8.5 mOhm parallel)
    c_bulk_min = 528e-6
    esr_par = 0.0085
    c_step = i_comm * esr_par + i_comm * 10e-6 / c_bulk_min  # 12.62 mV
    c_rip_steady = 0.005

    c_star_min_steady = c_raw_min - i_comm * (r_fuse_hot + r_pcb_comm) - c_rip_steady
    c_star_max_steady = c_raw_max + c_rip_steady
    c_sock_min_dyn = c_raw_min - i_comm * (r_fuse_hot + r_pcb_comm) - i_bob_max * r_sock_loop - c_rip_steady - c_step - meter
    c_harn_min_dyn = c_raw_min - i_comm * (r_fuse_hot + r_pcb_comm) - i_bob_max * r_harn_loop - c_rip_steady - c_step - meter
    c_out_max_dyn = c_raw_max + c_rip_steady + c_step + meter

    add_check("P03-1", "COMM BOB-socket min (460mA+step+meter)", c_sock_min_dyn, ">= 3.135 V", (c_sock_min_dyn - 3.135) * 1e3, "mV", c_sock_min_dyn >= 3.135)
    add_check("P03-2", "COMM BOB-80mm min (460mA+step+meter)", c_harn_min_dyn, ">= 3.135 V", (c_harn_min_dyn - 3.135) * 1e3, "mV", c_harn_min_dyn >= 3.135)
    add_check("P03-3", "COMM max (0mA+step+meter)", c_out_max_dyn, "<= 3.465 V", (3.465 - c_out_max_dyn) * 1e3, "mV", c_out_max_dyn <= 3.465)

    # --- 4. Window supervisor trip & re-enable margins (REF3425 + TLV902x) ---
    windows = {stem: window_thresholds(div, stem, ptol, (3.135, 3.465)) for stem in "EMC"}
    t_off_us = 1.0 + 0.05 + (10.1e3 * 50e-12 * math.log(3.465 / 0.8) * 1e6) + 0.12
    droop_2us = (i_comm / c_bulk_min) * (t_off_us * 1e-6)
    slew_V = 0.004  # Legacy design allowance; AUD-09 separately evaluates abrupt E5V loss.
    sock_branch = i_bob_max * r_sock_loop
    harn_branch = i_bob_max * r_harn_loop

    def window_checks(stem, rail, floor, ceiling, steady_min, steady_max,
                      uv_budget, ov_budget, ov_rearm_guard):
        w = windows[stem]
        cid = f"WIN-{stem}"
        uv_trip = w["uv_falling_V"]["min"] - uv_budget
        ov_trip = w["ov_V"]["max"] + ov_budget
        # Retain the original E/C OV re-arm guard as a separate design allowance.
        # R18/R23/R28 affect only UV. Use the 3.3 V guard also for the MCU window.
        uv_headroom = (steady_min - w["uv_rearm_V"]["max"]) * 1000
        ov_headroom = (w["ov_V"]["min"] - ov_rearm_guard - steady_max) * 1000
        add_check(cid + "1", f"{rail} UV falling min incl. {uv_budget*1000:g} mV budget",
                  uv_trip, f">= {floor:.3f} V", (uv_trip - floor) * 1000, "mV", uv_trip >= floor)
        add_check(cid + "2", f"{rail} UV re-arm headroom at {steady_min:.4f} V",
                  uv_headroom, "> 0 mV", uv_headroom, "mV", uv_headroom > 0)
        add_check(cid + "3", f"{rail} OV rising max incl. {ov_budget*1000:g} mV budget",
                  ov_trip, f"<= {ceiling:.3f} V", (ceiling - ov_trip) * 1000, "mV", ov_trip <= ceiling)
        add_check(cid + "4", f"{rail} OV re-arm headroom at {steady_max:.4f} V",
                  ov_headroom, "> 0 mV", ov_headroom, "mV", ov_headroom > 0,
                  f"Includes {ov_rearm_guard*1000:g} mV guard.")

    window_checks("E", "E5V", 4.750, 5.250, e_out_min_steady, e_out_max_steady,
                  slew_V, slew_V, 0.008)
    # Common MCU rail design limits for STM32G474, BMI088, VL53L1X and TCAN3413 VIO.
    window_checks("M", "MCU_3V3", 3.0, 3.6, mcu_min, mcu_max, slew_V + meter, slew_V + meter, 0.006)
    window_checks("C", "COMM_3V3 (socket)", 3.135, 3.465, c_star_min_steady, c_star_max_steady,
                  sock_branch + slew_V + meter, slew_V + meter, 0.006)
    harness_trip = windows["C"]["uv_falling_V"]["min"] - harn_branch - slew_V - meter
    add_check("WIN-C1b", "COMM UV falling min at BOB 80mm", harness_trip, ">= 3.135 V",
              (harness_trip - 3.135) * 1000, "mV", harness_trip >= 3.135)

    # --- 5. DE Interlock & J_RUN voltage (P04) ---
    r_rt, r_rb = div["J_RUN"]["rt_ohm"], div["J_RUN"]["rb_ohm"]
    j2_low_gain = 1 / (1 + r_rt * (1 + gtol) / (r_rb * (1 - gtol)))
    j2_high_gain = 1 / (1 + r_rt * (1 - gtol) / (r_rb * (1 + gtol)))
    v_jrun_min = e_raw_min * j2_low_gain
    v_jrun_max = e_raw_max * j2_high_gain
    add_check("P04-1", "J_RUN closed min vs 74LVC30 VIH(2.0V)", v_jrun_min, ">= 2.00 V", v_jrun_min - 2.00, "V", v_jrun_min >= 2.00)
    add_check("P04-2", "J_RUN closed max vs 5.5V abs (Ioff)", v_jrun_max, "<= 3.60 V", 3.60 - v_jrun_max, "V", v_jrun_max <= 3.60)
    add_check("P04-3", "DE total cutoff budget [BENCH: TLV902x]", t_off_us, "<= 3.00 us", 3.00 - t_off_us, "us", t_off_us <= 3.00, f"Natural droop={droop_2us*1e3:.2f} mV")

    # --- 6. Thermal estimates at 70 C ambient ---
    eff_min = 0.88
    p_buck_e = e_raw_max * 0.490 * (1.0 / eff_min - 1.0)
    p_buck_c = c_raw_max * i_comm * (1.0 / eff_min - 1.0)
    rja = 107.8  # LMR51420 DDC JEDEC ref C/W
    tj_e = 70.0 + p_buck_e * rja
    tj_c = 70.0 + p_buck_c * rja
    add_check("THM-1", "LMR51420 E5V est Tj @ 70C (490mA)", tj_e, "<= 125.0 C", 125.0 - tj_e, "C", tj_e <= 125.0, f"P={p_buck_e:.3f} W [BENCH]")
    add_check("THM-2", "LMR51420 COMM est Tj @ 70C (460mA)", tj_c, "<= 125.0 C", 125.0 - tj_c, "C", tj_c <= 125.0, f"P={p_buck_c:.3f} W [BENCH]")

    # --- 7. Intermediate 12 V power budget vs P-D2 Mean Well RSDW08F-12 (8 W) ---
    p_12v = (e_raw_max * 0.490 + c_raw_max * i_comm) / eff_min + 0.15
    add_check("BUS-1", "12V bus max load vs RSDW08F-12 (8.0W)", p_12v, "<= 8.00 W", 8.00 - p_12v, "W", p_12v <= 8.00, f"I_12V={p_12v/11.4:.3f} A @ 11.4V")

    # ML-X120 User Guide section 1.2.4.3: emitter at GND, 1..10 mA collector.
    # R42 drives a high-impedance MCU input and is outside the collector load path.
    r43, r49, tol = 1500.0, 470.0, 0.01
    sync_min_mA = 1000 * (mcu_min - 0.4) / (r43 * (1 + tol))
    sync_max_mA = 1000 * (mcu_max - 0.0) / (r43 * (1 - tol))
    sync_margin = min(sync_min_mA - 1.0, 10.0 - sync_max_mA)
    add_check("F07-1", f"ML-X120 SYNC sink current {sync_min_mA:.3f}..{sync_max_mA:.3f} mA",
              sync_min_mA, "1..10 mA", sync_margin, "mA", sync_margin >= 0,
              "V_CE(sat) = 0.0..0.4 V; R43 = 1.5 kOhm +/-1%.")
    rating_mW = spec["a03_0402_limits"]["p_max_W_70C"] * 1000
    r43_power = mcu_max ** 2 / (r43 * (1 - tol))
    r49_power = mcu_max ** 2 / (r49 * (1 - tol))

    def power_check(cid, name, watts):
        mw = watts * 1000
        add_check(cid, name, mw, f"<= {rating_mW:g} mW", rating_mW - mw, "mW", mw <= rating_mW)

    power_check("F07-2", "R43 max power, collector at 0 V", r43_power)

    # All four contacts closed: R49 feeds four parallel (series + pulldown)
    # branches. For lowest victim voltage use maximum victim series R, minimum
    # series R in the other three, and minimum pulldowns throughout.
    def dock_pin_ratio(feed, series, other_series, pull, victim_pull):
        load_conductance = 1 / (series + victim_pull) + 3 / (other_series + pull)
        return victim_pull / (series + victim_pull) / (1 + feed * load_conductance)

    series = 1000.0  # R50..R53, +/-1%
    pull = 10000.0  # RN9, +/-2% model
    pull_min = pull * 0.98
    worst = (r49 * (1 + tol), series * (1 + tol), series * (1 - tol), pull_min)
    ratio = dock_pin_ratio(*worst, pull_min)
    pin_min, vih = mcu_min * ratio, mcu_min * 0.7  # VIH tracks the same VDD
    pin_nom = 3.3 * dock_pin_ratio(r49, series, series, pull, pull)
    db_pull = 5100.0
    pb6_min = mcu_min * dock_pin_ratio(*worst, 1 / (1 / pull_min + 1 / db_pull))
    pb6_nom = 3.3 * dock_pin_ratio(r49, series, series, pull, 1 / (1 / pull + 1 / db_pull))
    add_check("D08-1", "Four contacts closed, PWR_CR3.UCPD_DBDIS=1", pin_min,
              ">= 0.7*VDD", (pin_min - vih) * 1000, "mV", ratio >= 0.7,
              f"Minimum {ratio:.6f}*VDD. At 3.135 V, VIH={vih:.4f} V; nominal pin at 3.3 V={pin_nom:.4f} V.")
    power_check("D08-2", "R49 max power, direct feed short to GND", r49_power)

    # --- 8. A03 0402 resistor power & voltage check (<= 63 mW @ 70 C, <= 50 V) ---
    a03_cases = [
        ("R_RUN_SRC (1.5k shorted pin1->GND)", (e_raw_max ** 2) / 1500.0, e_raw_max),
        ("R_RUN_RET (2.2k @ max V_JRUN)", (v_jrun_max ** 2) / 2200.0, v_jrun_max),
        ("R_FB_ET (9.76k @ E5V_RAW)", ((e_raw_max - 0.6) ** 2) / 9760.0, e_raw_max),
        ("R_FB_CT (4.53k @ COMM_RAW)", ((c_raw_max - 0.6) ** 2) / 4530.0, c_raw_max),
        ("R_WIN_E_UV_T @ 5.25V", ((5.25 - 2.5) ** 2) / div["WIN_E_UV"]["rt_ohm"], 5.25),
        ("R_WIN_C_UV_B (10.0k @ 2.5V)", (2.5 ** 2) / 10000.0, 2.5),
        ("R_LTC_12V_UV_T (191k @ 16V fault)", ((16.0 - 0.5) ** 2) / 191000.0, 16.0),
        ("R_LED (1.0k @ 3.3V)", ((3.3 - 1.8) ** 2) / 1000.0, 3.3),
        # Retain the legacy 63 mW screen for each 330 Ohm element of the R6 SIP (RN5/RN6).
        ("RN5/RN6 SIP element (330R)", mcu_max ** 2 / (330.0 * 0.98), mcu_max),
        ("R43 pull-up", r43_power, mcu_max),
        ("R49 short", r49_power, mcu_max),
    ]
    worst_name, worst_power, _ = max(a03_cases, key=lambda case: case[1])
    power_check("A03-1", f"Highest resistor power screened to 0402 limit ({worst_name})", worst_power)

    # --- 9. RS-485 idle failsafe bias (F03, R6: D13 MBR0520LT1G Vf<=0.35V + 330R SIP5 +-2% + 2x 120R +-1% + 4 UL=3k) ---
    r_term_par = (120.0 * 0.99) / 2.0
    r_ul = 12000.0 / 4.0  # 4 standard 1-UL receivers in parallel = 3 kOhm
    r_load = (r_term_par * r_ul) / (r_term_par + r_ul)
    vf_bias_schottky = 0.350  # Conservative Vf @ ~18 mA; strict >200 mV limit is Vf < 0.623 V
    r_bias_max = 330.0 * 1.02
    v_idle_mV = (3.135 - vf_bias_schottky) * r_load / (2.0 * r_bias_max + r_load) * 1e3
    add_check("F03-1", "RS-485 idle V(A-B) @ 3.135V min w/ D13 Vf=0.35V (4 UL)", v_idle_mV, "> 200.0 mV", v_idle_mV - 200.0, "mV", v_idle_mV > 200.0)

    window_summary = {
        f"WIN_{stem}_{edge}_V": {k: round(v, 4) for k, v in bounds[field].items()}
        for stem, bounds in windows.items()
        for edge, field in (("UV", "uv_falling_V"), ("OV", "ov_V"))
    }
    information = {
        "window_model": {
            "status": "INFO",
            "note": ("[BENCH] UV feedback R18/R23/R28 = 4.7 MOhm +/-1%. Precision dividers use "
                     "+/-0.25% (bounds 0.1% + 25 ppm/K over 45 K). FAST_OK high = COMM_3V3 "
                     "(3.135..3.465 V for E/M, tracks C for WIN-C); low = 0 V. "
                     "OV has no external hysteresis. Check actual FAST_OK levels, intrinsic comparator "
                     "hysteresis and delay on hardware. MCU design limits 3.0..3.6 V cover STM32G474, "
                     "BMI088, VL53L1X and TCAN3413 VIO."),
        },
        "AUD-03": supervisor_sweep(j2_low_gain, j2_high_gain),
        "AUD-09": collapse_report(i_e5v, windows["E"]["uv_falling_V"]["min"], 4.750, slew_V),
        "D08-PB6": {
            "status": "WARN", "nominal_3V3_V": pb6_nom, "min_V": pb6_min, "VIH_at_min_V": vih,
            "note": (f"[BENCH] With PB6's 5.1 kOhm UCPD pulldown active, PB6 = {pb6_nom:.4f} V "
                     f"at nominal parts/3.3 V, {pb6_min:.4f} V at the low corner (VIH {vih:.4f} V). "
                     "High is not guaranteed before setting PWR_CR3.UCPD_DBDIS=1."),
        },
        "AUD-04": {"status": "INFO", "note": "[BENCH] Copper allowances are 9.5 mV (E5V) and "
                   "4.6 mV (COMM trunk). Verify actual assembled drops under load."},
        "AUD-07": {"status": "INFO", "note": "Mitigated in Rev R6 via series Schottky D13 "
                   "(MBR0520LT1G, SOD-123, COMM_3V3 -> RN5.1) + RN5/RN6 = 330 Ohm (4605X-101-331LF). "
                   "Blocks 8.46 mA/ch reverse feed when COMM_3V3=0 V; V(A-B)=221.8 mV @ Vf=0.35 V."},
        "AUD-08": {"status": "WARN", "note": "A buck high-side short can apply 12 V downstream. "
                   "D2/D3 are transient clamps; sustained OV disconnect remains open."},
        "AUD-01": {"status": "INFO", "note": "[FAB-HOLD] Verify the FA249 header spacing with calipers."},
    }
    passed_all = all(c["status"] == "PASS" for c in checks)
    return {
        "overall": "PASS" if passed_all else "FAIL",
        "pass_count": sum(1 for c in checks if c["status"] == "PASS"),
        "fail_count": sum(1 for c in checks if c["status"] == "FAIL"),
        "summary_rails": {
            "E5V_RAW_V": [round(e_raw_min, 4), round(e_raw_nom, 4), round(e_raw_max, 4)],
            "E5V_CN7_dyn_V": [round(e_out_min_dyn, 4), round(e_out_max_dyn, 4)],
            "E5V_ILIM_mA": [round(i_os_min_mA, 2), round(i_os_max_mA, 2)],
            "COMM_RAW_V": [round(c_raw_min, 4), round(c_raw_nom, 4), round(c_raw_max, 4)],
            "COMM_BOB_sock_dyn_V": [round(c_sock_min_dyn, 4), round(c_out_max_dyn, 4)],
            "COMM_BOB_80mm_dyn_V": [round(c_harn_min_dyn, 4), round(c_out_max_dyn, 4)],
            **window_summary,
            "DE_cutoff_us": round(t_off_us, 3),
        },
        "checks": checks,
        "window_thresholds": windows,
        "sync_sink_mA": {"min": sync_min_mA, "max": sync_max_mA},
        "information": information,
    }


def main() -> int:
    ap = argparse.ArgumentParser(description="Verify clean-sheet nucleo-carrier-next power & protection margins.")
    ap.add_argument("--json", dest="json_path", help="Optional path to write JSON report.")
    args = ap.parse_args()

    spec = build_spec()
    res = evaluate(spec)

    if args.json_path:
        with open(args.json_path, "w", encoding="utf-8", newline="\n") as fh:
            json.dump({"spec": spec, "result": res}, fh, ensure_ascii=False, indent=2)

    print(f"OVERALL: {res['overall']} ({res['pass_count']} PASS / {res['fail_count']} FAIL, deterministic checks)")
    print(f"{'ID':8s} | {'STATUS':6s} | {'VALUE':10s} | {'LIMIT':12s} | {'MARGIN':10s} | NAME")
    print("-" * 92)
    for c in res["checks"]:
        print(f"{c['id']:8s} | {c['status']:6s} | {c['value']:10.3f} | {c['limit']:12s} | {c['margin']:+7.2f} {c['unit']:2s} | {c['name']}")

    print("\nWindow thresholds (min / nominal / max)")
    for stem, window in res["window_thresholds"].items():
        print(f"  WIN-{stem}")
        for label, bounds in window.items():
            print(f"    {label:18s} {bounds['min']:.6f} / {bounds['nom']:.6f} / {bounds['max']:.6f}")

    print("\nINFO / WARN - bench measurements and open trade-offs")
    for key, item in res["information"].items():
        print(f"[{item['status']}] {key}: {item['note']}")
    collapse = res["information"]["AUD-09"]
    print(f"  AUD-09 from {collapse['start_V']:.6f} V at {collapse['load_A']*1000:g} mA "
          f"over {collapse['cutoff_us']} us. Ideal constant-current model:")
    print("   C_eff(uF)  dV/dt(mV/us)  drop(mV)  end(V)    margin(mV)  startup(ms)")
    for case in collapse["cases"]:
        print(f"   {case['C_eff_uF']:9.1f} {case['dV_dt_mV_per_us']:13.3f} "
              f"{case['drop_mV']:9.3f} {case['end_V']:9.6f} {case['margin_to_floor_mV']:10.4f} "
              f"{case['ideal_startup_ms']:11.6f}")
    if collapse["C_to_hold_floor_uF"] is not None:
        print(f"  Holding 4.750 V needs {collapse['C_to_hold_floor_uF']:.3f} uF effective; "
              f"the WIN-E1 4 mV slew allowance needs {collapse['C_for_slew_budget_uF']:.2f} uF.")

    return 0 if res["overall"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
