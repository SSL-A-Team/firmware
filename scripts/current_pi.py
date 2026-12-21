#!/usr/bin/env python3
"""Motor current PI: physical units <-> the motor's raw fixed point.

The wheel motor's current loop (motor-controller common/pid.c, fxptpi_*) runs
at the 40 kHz PWM rate on 12 bit quantities:

  current counts  measured and commanded current, 9000/4096 mA per count
  output counts   commanded voltage, 25200/4096 mV per count (BATTERY_VOLTAGE_MV)

So a gain of 1 count per count is 2.8 V/A. The raw constants are:

  kP  S07F10  output = kP / 1024 * error              Kp = kP / 1024 * 2.8        V/A
  kI  S05F13  integrator += kI / 8192 * error / sample Ki = kI / 8192 * 40e3 * 2.8 V/(A s)
  ilim S12F0  integrator clamp in output counts       (4095 = 25.2 V), symmetric
  anti_jitter S12F0 current counts                    (455 = 1 A); 0 disables
  filter_len        moving average length, 40 kHz samples, a power of two 2..32

The filter length sets the loop delay, so it travels with the gains.

The motor and board both refuse values outside BOUNDS. MOTOR_CURRENT_PI
carries the raw integers; this module is where physical units are converted.

The linear model below (PI zero cancelling the R/L pole, crossover at Kp/L, a
pure delay from the moving average plus about 1.5 samples) is a first estimate
for choosing test points, not a substitute for the Part 1 measurements.

Run it to print the shipped gains and the model's margins:
  python3 scripts/current_pi.py
  python3 scripts/current_pi.py --kp 0.6 --zero-hz 340 --ilim-v 25.2 --filter-len 8
"""

import argparse
import math
from dataclasses import dataclass

CURRENT_LSB_A = 9.0 / 4096
VOLTAGE_LSB_V = 25.2 / 4096
COUNT_RATIO_V_PER_A = VOLTAGE_LSB_V / CURRENT_LSB_A  # 2.8
LOOP_RATE_HZ = 40_000

KP_SCALE = 1 << 10  # S07F10
KI_SCALE = 1 << 13  # S05F13

# Hard bounds, matching CURRENT_PI_* in motor-controller common/6step_current.h
# and PI_* in control-board bench-wheel-torque.
BOUNDS = {
    "kp": (0, 2048),
    "ki": (0, 2048),
    "ilim": (0, 4095),
    "anti_jitter": (0, 455),
    "filter_len": (2, 32),  # CCM_CURRENT_FILTER_LEN_MIN/MAX, and a power of two
}
FILTER_LEN_DEFAULT = 32

# Shipped wheel-torque constants (motor-controller bin/wheel-torque/main.c)
SHIPPED = dict(kp=338 * 3, ki=145 * 3, ilim=4095, anti_jitter=0, filter_len=FILTER_LEN_DEFAULT)

# Model assumptions: motor inductance from the firmware comments (0.33 mH), loop
# resistance measured in commutation lock (0.87 ohm at 800 mA), and the feedback
# delay of an N tap moving average ((N - 1) / 2 samples) plus about 1.5 samples
# of compute and PWM update.
MODEL_L_H = 0.33e-3
MODEL_R_OHM = 0.88


def loop_delay_s(filter_len: int) -> float:
    return ((filter_len - 1) / 2 + 1.5) / LOOP_RATE_HZ


MODEL_DELAY_S = loop_delay_s(FILTER_LEN_DEFAULT)


@dataclass
class RawPi:
    kp: int
    ki: int
    ilim: int
    anti_jitter: int
    filter_len: int = FILTER_LEN_DEFAULT

    def check(self):
        for name, (lo, hi) in BOUNDS.items():
            v = getattr(self, name)
            if not lo <= v <= hi:
                raise ValueError(f"{name} = {v} outside [{lo}, {hi}]")
        if self.filter_len & (self.filter_len - 1):
            raise ValueError(f"filter_len = {self.filter_len} is not a power of two")
        return self

    def as_param_values(self):
        """Values after MOTOR_INDEX in a MOTOR_CURRENT_PI command."""
        return [float(self.kp), float(self.ki), float(self.ilim), float(self.anti_jitter), float(self.filter_len)]


@dataclass
class PhysicalPi:
    kp_v_per_a: float
    ki_v_per_as: float
    ilim_v: float
    anti_jitter_a: float
    filter_len: int = FILTER_LEN_DEFAULT


def to_raw(p: PhysicalPi) -> RawPi:
    """Nearest raw constants; raises if any falls outside BOUNDS."""
    return RawPi(
        kp=round(p.kp_v_per_a / COUNT_RATIO_V_PER_A * KP_SCALE),
        ki=round(p.ki_v_per_as / COUNT_RATIO_V_PER_A / LOOP_RATE_HZ * KI_SCALE),
        ilim=round(p.ilim_v / VOLTAGE_LSB_V),
        anti_jitter=round(p.anti_jitter_a / CURRENT_LSB_A),
        filter_len=p.filter_len,
    ).check()


def to_physical(r: RawPi) -> PhysicalPi:
    return PhysicalPi(
        kp_v_per_a=r.kp / KP_SCALE * COUNT_RATIO_V_PER_A,
        ki_v_per_as=r.ki / KI_SCALE * LOOP_RATE_HZ * COUNT_RATIO_V_PER_A,
        ilim_v=r.ilim * VOLTAGE_LSB_V,
        anti_jitter_a=r.anti_jitter * CURRENT_LSB_A,
        filter_len=r.filter_len,
    )


def model(r: RawPi, inductance_h=MODEL_L_H, resistance_ohm=MODEL_R_OHM, delay_s=None):
    """First-order estimates: PI zero, crossover and phase margin."""
    p = to_physical(r)
    if delay_s is None:
        delay_s = loop_delay_s(r.filter_len)
    zero_hz = p.ki_v_per_as / p.kp_v_per_a / (2 * math.pi) if p.kp_v_per_a else float("nan")
    plant_pole_hz = resistance_ohm / inductance_h / (2 * math.pi)
    crossover_rad = p.kp_v_per_a / inductance_h
    phase_margin_deg = 90 - math.degrees(crossover_rad * delay_s)
    return dict(
        zero_hz=zero_hz,
        plant_pole_hz=plant_pole_hz,
        crossover_hz=crossover_rad / (2 * math.pi),
        phase_margin_deg=phase_margin_deg,
        delay_s=delay_s,
    )


def describe(name: str, r: RawPi):
    p = to_physical(r)
    m = model(r)
    print(f"{name}: kP {r.kp} kI {r.ki} ilim {r.ilim} anti_jitter {r.anti_jitter} filter_len {r.filter_len}")
    print(f"  Kp {p.kp_v_per_a:.3f} V/A  Ki {p.ki_v_per_as:.0f} V/(A s)  ilim {p.ilim_v:.2f} V  "
          f"anti_jitter {p.anti_jitter_a * 1000:.0f} mA")
    print(f"  model: PI zero {m['zero_hz']:.0f} Hz (R/L pole {m['plant_pole_hz']:.0f} Hz), "
          f"crossover {m['crossover_hz']:.0f} Hz, phase margin {m['phase_margin_deg']:.0f} deg "
          f"(loop delay {m['delay_s'] * 1e6:.0f} us)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--kp", type=float, help="Kp, V/A")
    ap.add_argument("--zero-hz", type=float, help="PI zero; Ki = Kp * 2 pi zero")
    ap.add_argument("--ilim-v", type=float, default=4095 * VOLTAGE_LSB_V, help="integrator clamp, V (default full scale)")
    ap.add_argument("--anti-jitter-ma", type=float, default=0.0)
    ap.add_argument("--filter-len", type=int, default=FILTER_LEN_DEFAULT,
                    help="current moving average length, a power of two 2..32")
    args = ap.parse_args()

    print(f"1 current count {CURRENT_LSB_A * 1e3:.4f} mA, 1 output count {VOLTAGE_LSB_V * 1e3:.4f} mV, "
          f"ratio {COUNT_RATIO_V_PER_A:.3f} V/A; model L {MODEL_L_H * 1e3:.2f} mH, R {MODEL_R_OHM} ohm\n")
    describe("shipped (x3)", RawPi(**SHIPPED))
    print()
    print("filter_len  delay_us   PM 60: f_c   kP   kI   PM 45: f_c   kP   kI   PM 30: f_c   kP   kI")
    for n in (32, 16, 8, 4, 2):
        delay = loop_delay_s(n)
        cols = []
        for pm in (60, 45, 30):
            wc = math.radians(90 - pm) / delay
            kp = wc * MODEL_L_H
            zero = MODEL_R_OHM / MODEL_L_H / (2 * math.pi)
            r = RawPi(round(kp / COUNT_RATIO_V_PER_A * KP_SCALE),
                      round(kp * 2 * math.pi * zero / COUNT_RATIO_V_PER_A / LOOP_RATE_HZ * KI_SCALE), 4095, 0, n)
            over = "*" if r.kp > BOUNDS["kp"][1] or r.ki > BOUNDS["ki"][1] else " "
            cols.append(f"{wc / 2 / math.pi:7.0f} {r.kp:4d} {r.ki:4d}{over}")
        print(f"{n:10d} {delay * 1e6:9.0f}   " + "   ".join(cols))
    print("(* outside the firmware bounds; kI places the PI zero on the model R/L pole)")

    if args.kp is not None:
        zero = args.zero_hz if args.zero_hz is not None else MODEL_R_OHM / MODEL_L_H / (2 * math.pi)
        p = PhysicalPi(args.kp, args.kp * 2 * math.pi * zero, args.ilim_v, args.anti_jitter_ma / 1000,
                       args.filter_len)
        r = to_raw(p)
        print()
        describe("requested", r)
        back = to_physical(r)
        print(f"  quantization: Kp {100 * (back.kp_v_per_a / p.kp_v_per_a - 1):+.2f}%, "
              f"Ki {100 * (back.ki_v_per_as / p.ki_v_per_as - 1):+.2f}%")
        print(f"  MOTOR_CURRENT_PI values: [MOTOR_INDEX, {', '.join(str(int(v)) for v in r.as_param_values())}]")


if __name__ == "__main__":
    main()
