"""Drive parameters of Table 2 and controller values of Table 3 (IEEE Access v7 manuscript).

Every value carries its origin as stated in the manuscript. Values marked ASSUMED-REBUILD
are not given in the manuscript and were chosen for this rebuild; they are listed in
README.md and can be changed here.
"""
from dataclasses import dataclass, replace
import math

import numpy as np


@dataclass(frozen=True)
class Motor:
    Rs: float = 0.0101      # ohm      Table 2: assumed, 5 % copper loss
    Ld: float = 80e-6       # H        Table 2: derived
    Lq: float = 160e-6      # H        Table 2: derived (saliency 2, assumed)
    psi: float = 0.1078     # Wb       Table 2: derived
    p: int = 3              # -        Table 2: assumed pole pairs
    Vdc: float = 345.0      # V        Table 2: published [48]
    Imax: float = 800.0     # A        Table 2: assumed peak current
    Ts: float = 1.0 / 6000  # s        update period = 1/(2 f_PWM); 83.3 us at 3 kHz (Table 3)


NOMINAL = Motor()
T_PEAK = 440.0              # N m      Table 2: published
P_PEAK = 194e3              # W        Table 2: published
SIGMA_I = 0.5               # A        Table 2: current-sensor noise (std)
SIGMA_W = 0.2               # rad/s    ASSUMED-REBUILD: speed-measurement noise (not in manuscript)
DEADTIME = 2e-6             # s        Section II-A


@dataclass(frozen=True)
class Vehicle:
    m: float = 1760.0       # kg       published [48]
    G: float = 9.03         # -        published [48]
    Rw: float = 0.334       # m        computed from tyre 235/45R18
    Cd: float = 0.23        # -        published [48]
    Af: float = 2.30        # m2       assumed
    Cr: float = 0.008       # -        assumed
    Jw: float = 2 * 1.2     # kg m2    assumed rear-wheel inertia
    Jm: float = 0.05        # kg m2    ASSUMED-REBUILD: rotor inertia (precursor code value)
    rho: float = 1.225      # kg/m3    ASSUMED-REBUILD: air density
    g: float = 9.81


VEHICLE = Vehicle()

# Table 3 and Section III
KZ = 0.25                   # regulator gain
KV = 600.0                  # A/(V s) voltage-loop gain
V_THR = 0.95                # voltage-loop threshold, multiple of Vb
OVM = 1.10                  # regulator output limit, multiple of Vb
VG = 1.0                    # governor voltage limit, multiple of Vb
IG = 1.05                   # governor current limit, multiple of Imax
N_GOV = 11                  # governor horizon
TV_TIGHT = 0.91             # V   tightened governor back-off: 99.9th pct of the one-step prediction update (dev seeds, macros_extra.csv UvOne)
TI_TIGHT = 4.53             # A   (UiOne); v7 values 8.2 V / 24 A kept as TV_TIGHT_V7 / TI_TIGHT_V7
TV_TIGHT_V7 = 8.2
TI_TIGHT_V7 = 24.0


def motor_at(f_pwm_hz, double=True, base=NOMINAL):
    """Motor record whose Ts is the update period for a PWM frequency."""
    return replace(base, Ts=1.0 / ((2.0 if double else 1.0) * f_pwm_hz))


def rpm2rad(n):
    return n * 2.0 * math.pi / 60.0


def te_model(m, i_d, i_q):
    """Torque (4)."""
    return 1.5 * m.p * (m.psi * i_q + (m.Ld - m.Lq) * i_d * i_q)


def dq_ref(m, T, wm, Vdc=None, Plim=P_PEAK, n_grid=241):
    """Reference generator of Section III-B.

    Smallest |i| meeting torque (4), |i| <= Imax, the steady voltage bound 0.95 Vb with
    Vb = Vdc/sqrt(3) from the measured DC voltage, and the peak power limit. If no
    current pair meets T, T is reduced in steps of 3 % (as in the precursor code).
    """
    Vdc = m.Vdc if Vdc is None else Vdc
    sign = 1.0 if T >= 0 else -1.0
    T = abs(T)
    if Plim is not None and abs(wm) > 1.0:
        T = min(T, Plim / abs(wm))
    we = m.p * abs(wm)
    vlim = V_THR * Vdc / math.sqrt(3.0)
    id_grid = np.linspace(-m.Imax, 0.0, n_grid)
    denom = 1.5 * m.p * (m.psi + (m.Ld - m.Lq) * id_grid)
    for _ in range(200):
        iq = T / denom
        mag = np.hypot(id_grid, iq)
        vd = m.Rs * id_grid - we * m.Lq * iq
        vq = m.Rs * iq + we * (m.Ld * id_grid + m.psi)
        ok = (mag <= m.Imax) & (np.hypot(vd, vq) <= vlim)
        if ok.any():
            k = np.where(ok)[0][np.argmin(mag[ok])]
            return float(id_grid[k]), float(sign * iq[k]), float(sign * T)
        T *= 0.97
    return 0.0, 0.0, 0.0


# Plant cases of Section IV-B (Table 6); scale factors on the plant only.
CASES = {
    "Nominal": {},
    "Rs+50%": {"Rs": 1.5},
    "L+20%": {"Ld": 1.2, "Lq": 1.2},
    "L-20%": {"Ld": 0.8, "Lq": 0.8},
    "L-30%": {"Ld": 0.7, "Lq": 0.7},
    "Lq-20%": {"Lq": 0.8},
    "psi-10%": {"psi": 0.9},
    "psi-15%": {"psi": 0.85},
    "psi+5%": {"psi": 1.05},
    "Hot": {"psi": 0.9, "Rs": 1.4},
    "Vdc-15%": {"Vdc": 0.85},
    "Sat3000": {},
    "Sat1500": {},
    "Sat800": {},
}
ISAT = {"Sat3000": 3000.0, "Sat1500": 1500.0, "Sat800": 800.0}


def plant_case(m, case):
    sc = CASES[case]
    return replace(m, **{k: getattr(m, k) * v for k, v in sc.items()}), ISAT.get(case)
