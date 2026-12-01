# SPDX-License-Identifier: CERN-OHL-S-2.0
"""Reproduce the P2.5 design budgets (SI units). Run with Python 3.

The comparisons below test the arithmetic against stated assembly and test
limits. They do not substitute for testing a wired unit or a fault waveform.
"""
from math import log, pi, sqrt


def limit(name, actual, bound, *, minimum=True):
    comparison = ">=" if minimum else "<="
    print(f"{name:<53} {actual:10.6f} {comparison} {bound:.6f}")
    if (minimum and actual < bound) or (not minimum and actual > bound):
        raise ValueError(name)


def show(name, value):
    print(f"{name:<53} {value:10.6f}")


def ratio(top, bottom, error):
    return (top / bottom) * (1 + error) / (1 - error)


def main():
    print("1. Supply, temperature, and lumped copper budgets")
    hot_copper = 1.724e-8 * (1 + 0.00393 * (85 - 20))
    for um in (35, 17.5):
        show(f"Copper at 85 C, {um} um (milliohm/square)",
             hot_copper / (um * 1e-6) * 1000)
    show("Example 0.30-mm finished via/20-um barrel (mohm)",
         hot_copper * .0016 / (pi * .00030 * .000020) * 1000)

    comm = 4 * .095 + .060 + .020
    nucleo = .160 + .010 + .0011 + .020 + .070 + .010 + .001
    show("Nucleo + sensors + CAN VIO (A), ST-LINK excluded", nucleo)
    show("Remaining upstream allowance for ST-LINK etc. (A)", .380 - nucleo)
    show("U12 thermal estimate at nominal design load (W)", (5.25 - 3.20) * nucleo)
    show("U6 thermal bound excluding faults (W)", (6.24 - 4.938) * .382 + 6.24 * .009)
    show("Communications maximum simultaneous allocation (A)", comm)
    vin_floor, vboost_floor, efficiency = 3.90, 4.30, .80
    buck = 3.44 * comm / (efficiency * vin_floor) + .002
    boost = 6.24 * .391 / (efficiency * vboost_floor)
    common = buck + boost + .020
    resistance = .070 + .020 + .03074 + .140 + .360
    vin_common = 5.15 - common * resistance - .070
    vin_buck = vin_common - buck * .460 - .025
    show("Buck / boost / common design current (A), buck", buck)
    show("Boost input (A)", boost)
    limit("Common current below lowest U16 limit (A)", common, 1.399, minimum=False)
    limit("Protected VIN / J24 input (V)", vin_common, vboost_floor)
    limit("Buck input at 5.15 V with load (V)", vin_buck, vin_floor)
    limit("VIN above maximum 3.60-V cold-start level (V)", vin_buck, 3.60)
    limit("CN7-6 including U14, copper and contacts (V)",
          4.938 - .380 * (.135 + .020 + .020) - .030, 4.75)
    limit("CN7-6 upper DC bound (V)", 5.173, 5.25, minimum=False)
    limit("Boost-to-U6 headroom (V)", 6 * .96 - .080 - 5.173, .235)

    print("\n2. Adjustment, distributed supply and TX interlocks")
    # EVM R11 + R9 feed FB; R16 returns FB to ground.
    resistor_error = .001 + 45 * 25e-6      # component film 0..70 C
    top = 23200 + 442
    fb_error = 115e-9 * top * (1 + resistor_error)
    set_lo = .985 * (1 + ratio(top, 10000, -resistor_error)) - fb_error
    set_hi = 1.010 * (1 + ratio(top, 10000, resistor_error)) + fb_error
    show("Fixed-divider nominal, bias excluded (V)", 1 + top / 10000)
    show("Static low from IC and divider specifications (V)", set_lo)
    show("Static high from IC and divider specifications (V)", set_hi)
    evm_lo, evm_hi = set_lo - .010, set_hi + .010
    show("EVM low including qualified residual (V)", evm_lo)
    show("EVM high including qualified residual (V)", evm_hi)
    shunt_lo, shunt_hi = 2.49062 - .003, 2.50937 + .003
    u13_lo = shunt_lo + .4925 * (1 + ratio(1050, 2490, -.0035)) - 15e-9 * 1050
    u13_hi = shunt_hi + .5075 * (1 + ratio(1050, 2490, .0035)) + 15e-9 * 1050
    fast_lo = (shunt_lo - .015) * (1 + ratio(1000, 3400, -resistor_error))
    fast_hi = (shunt_hi + .015) * (1 + ratio(1000, 3400, resistor_error))
    sense = comm * (2 * .020 / 2) + .003  # J23.5/.7 and .6/.8 parallel pairs
    remote = .025
    for name, value in (("U13 lowest", u13_lo), ("U13 highest", u13_hi),
                        ("U17 lowest", fast_lo), ("U17 highest", fast_hi)):
        show(f"{name} threshold (V)", value)
    limit("Lowest settled sense vs both release thresholds (V)",
          evm_lo - sense, max(u13_hi, fast_hi))
    limit("Terminal lower bound at first enable (U13, V)", u13_lo - remote, 3.135)
    limit("Terminal lower bound at settled supply (V)", evm_lo - sense - remote, 3.135)
    # Includes 20 mV for reverse differential return offsets, ringing, and
    # post-load-step cable peaking at the remote positive terminal.
    limit("Terminal high bound, remote positive excursion (V)", evm_hi + .020, 3.465, minimum=False)
    overdrive = .005 * (1 + ratio(1000, 3400, resistor_error))
    hold_loss = comm * (.025 + 3e-6 / 160e-6)
    limit("Terminal at last active drive, supply loss (V)",
          fast_lo - overdrive - remote - hold_loss, 3.135)
    rts_release = 1.05e4 * 100e-12 * log(3.465 / .8)
    show("RTS 10k +5%, 100pF to SP3485 VIL (us)", rts_release * 1e6)
    limit("Overall 3 us budget after gate/RTS/SP disable (us)",
          3 - (.012 + 2 * .019 + rts_release * 1e6 + .120), 0)
    term = 120 * .99 / 2
    # Four receivers, each treated as 12 kohm differential, including carrier.
    parallel_load = 1 / (1 / term + 4 / 12000)
    idle = 3.135 * parallel_load / (2 * 390 * 1.01 + parallel_load)
    limit("Ideal static idle at four 12k receivers (V)", idle, .200)

    print("\n3. Single-step pulse budgets, distinct from live measurements")
    r74, r75 = .400, .300
    input_cap_max, step, l_loop, damp_cap_min = 100e-6, 5.25, 1e-6, 30e-6
    show("Rejected 0.22-ohm case with 0.20-ohm floor (A)", step / .20)
    populated_c = (47 * 1.20 + 5 * 2.2 * 1.10 + .10 * 1.10 + 22 * 1.20) * 1e-6
    limit("Installed input capacitor nominal tolerance sum (uF)",
          populated_c * 1e6, input_cap_max * 1e6, minimum=False)
    limit("IC VIN positive unloaded passive-step ceiling (V)",
          step * (1 + sqrt(input_cap_max / 4e-6)), 65, minimum=False)
    limit("External 25 V capacitor positive step bound (V)",
          step * (1 + sqrt(input_cap_max / damp_cap_min)), 25, minimum=False)
    show("R74 single-step current ceiling (A)", step / r74)
    limit("External harness mode damping ratio", r74 / (2 * sqrt(l_loop / damp_cap_min)), 1)
    energy = .5 * input_cap_max * step ** 2
    show("Total passive charging loss bound (J)", energy)
    show("R74 branch incremental I^2t (A^2s)", energy / r74)
    # The incremental common source current can also recharge C24; R75 is
    # upstream of C24. Its own budget uses R75, not branch current in R74.
    baseline = common
    q = input_cap_max * step
    pulse_width = .001
    fuse_pulse = energy / r75 + 2 * baseline * q + baseline**2 * pulse_width
    limit("F1 full 1-ms plug interval incl baseline (A^2s)", fuse_pulse, .405 * .22, minimum=False)
    limit("Fully enhanced FET on branch step + baseline (A)",
          step / (r74 + r75) + baseline, 17.5, minimum=False)
    limit("1..5.25 V single-FET load line at 1 V (A)",
          (step - 1) / r75, 25 * (175 - 70) / (175 - 25), minimum=False)
    show("U16 common ramp, existing C24+100uF input (A)",
         30e-6 / 61.2e-9 * (816e-6 + input_cap_max))
    show("Illustrative cold start at 1.9 A for 15 ms (A^2s)", 1.9**2 * .015)
    show("D9 limited 50.4V/27-ohm, 1-ms 25C energy (J)", 41.4 * 50.4 / 27 * .001)
    show("25.2 V fault R75 source-only absolute ceiling (A)", 25.2 / r75)
    show("Worst single-FET 25.2V load-line peak (W)", 25.2**2 / (4 * r75))
    show("Peak protected TVS energy for 84A, 100us (J)", 84 * 11.2 * .0001)
    show("F1 I^2t for 84 A, 100us fault (A^2s)", 84**2 * .0001)


if __name__ == "__main__":
    main()
