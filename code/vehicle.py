"""Vehicle-level scenarios V1-V3 (Section IV-E, Table 7), rebuilt.

Road-load model with the parameters of Table 2. The manuscript describes the scenarios in
words only; the items marked ASSUMED-REBUILD below are this rebuild's choices.

V1 urban : third part of ECE-15 (0->50 km/h in 26 s, 12 s at 50, 50->35 in 8 s, 13 s at 35,
           35->0 in 12 s), 1 Hz speed loop as driver.
V2 uphill: 100 km/h on a 5 % grade, full torque from 0.5 s up to 130 km/h, then the torque is
           held at the road load.
V3 wet   : road-load torque at 60 km/h, full torque from 0.5 s (ASSUMED-REBUILD start time, as V2,
           so that the step lies inside the T_ov window), mu_peak 0.6, patch with 0.25 for 0.3 s from 1 s,
           traction control above 10 % slip, mu(l) = mu_peak sin(1.9 atan(10 l)), half the
           weight on the rear axle; motor-side inertia excludes the vehicle mass.
"""
import math
import random
from collections import deque

import numpy as np

import params as P
from experiments import build
from plant import Plant
from simulate import Modulator, movavg_centered

KMH = 1 / 3.6
T_MAX = 440.0
REF_EVERY = 1e-3        # ASSUMED-REBUILD: torque demand and dq references updated every 1 ms


def ece15_part3(t):
    """Speed profile in km/h."""
    pts = [(0, 0), (26, 50), (38, 50), (46, 35), (59, 35), (71, 0), (73, 0)]
    for (t0, v0), (t1, v1) in zip(pts[:-1], pts[1:]):
        if t <= t1:
            return v0 + (v1 - v0) * (t - t0) / (t1 - t0)
    return 0.0


def road_force(V, v, grade=0.0):
    th = math.atan(grade)
    roll = V.Cr * V.m * V.g * math.cos(th) * (1.0 if v > 0.1 else v / 0.1)
    return 0.5 * V.rho * V.Cd * V.Af * v * abs(v) + roll + V.m * V.g * math.sin(th)


def mu_of(lam, mu_pk):
    return mu_pk * math.sin(1.9 * math.atan(10.0 * lam))


def run_vehicle(name, scen, seed, f=3, delay=1, deadtime_ref="pwm", extra=None, oinf_bank=None,
                sigma_i=P.SIGMA_I, sigma_w=P.SIGMA_W):
    V = P.VEHICLE
    ctrl, cm, double = build(name, f, oinf_bank, extra)
    pm = cm
    Ts = cm.Ts
    rng = random.Random(seed)
    if scen == "V1":
        v0, dur, grade = 0.0, 73.0, 0.0
    elif scen == "V2":
        v0, dur, grade = 100 * KMH, 12.0, 0.05
    else:
        v0, dur, grade = 60 * KMH, 2.5, 0.0
    w0 = v0 / V.Rw * V.G
    if scen == "V3":
        J = V.Jm + V.Jw / V.G ** 2                        # wheel and motor only
    else:
        J = V.Jm + (V.Jw + V.m * V.Rw ** 2) / V.G ** 2    # rigid vehicle
    M_eq = (V.Jm * V.G ** 2 + V.Jw) / V.Rw ** 2 + V.m      # rigid-vehicle mass equivalent
    T0 = road_force(V, v0, grade) * V.Rw / V.G
    id0, iq0, _ = P.dq_ref(cm, T0, w0, Vdc=pm.Vdc)
    t_ref = (2 * Ts if double else Ts) if deadtime_ref == "pwm" else Ts
    pl = Plant(pm, w0, id0=id0, iq0=iq0, J=J, t_pwm=t_ref)
    mod = Modulator(Ts, double)
    ctrl.reset((id0, iq0), w0, pm.Vdc)
    q = deque([ctrl.vprev if hasattr(ctrl, "vprev") else (0.0, 0.0)] * delay, maxlen=delay)
    we0 = pm.p * w0
    v_ss = ctrl.vprev if hasattr(ctrl, "vprev") else (
        pm.Rs * id0 - we0 * pm.Lq * iq0, pm.Rs * iq0 + we0 * (pm.Ld * id0 + pm.psi))
    cur = mod(v_ss[0], v_ss[1], pl.th + 0.5 * we0 * Ts, pm.Vdc)
    n_rec = max(4, int(round(Ts / 12.5e-6)))
    k_ref = max(1, int(round(REF_EVERY / Ts)))
    # driver (V1): PI speed loop with 1 Hz bandwidth on the rigid-vehicle mass (ASSUMED-REBUILD form)
    kp = 2 * math.pi * 1.0 * M_eq * V.Rw / V.G           # N m per m/s
    ki = kp * 2 * math.pi * 0.2
    xi = T0
    v = v0                       # vehicle speed (V3: separate state)
    Tdem, idd, iqd, Teff = T0, id0, iq0, T0
    reached = None
    hold_T = None
    tc = 1.0                     # traction-control factor (V3)
    N = int(round(dur / Ts))
    acc = {"T": 0.0, "I": 0.0}
    out = {k: [] for k in ("T", "I", "Tref", "v", "vref", "alpha", "lam")}

    def rec(p):
        acc["T"] += p.Te
        acc["I"] += math.hypot(p.id, p.iq)

    for k in range(N):
        t = k * Ts
        w_meas = pl.w + rng.gauss(0.0, sigma_w)
        v_rigid = pl.w / V.G * V.Rw
        if scen != "V3":
            v = v_rigid
        if k % k_ref == 0:
            vm = w_meas / V.G * V.Rw
            if scen == "V1":
                vref = ece15_part3(t) * KMH
                e = vref - vm
                Tff = road_force(V, vm, 0.0) * V.Rw / V.G
                u = Tff + kp * e + xi - T0
                Tdem = max(-T_MAX, min(T_MAX, u))
                if abs(u) < T_MAX:
                    xi += ki * e * REF_EVERY
            elif scen == "V2":
                vref = 130 * KMH
                if reached is None and vm >= vref:
                    reached = t
                    hold_T = road_force(V, vm, grade) * V.Rw / V.G
                Tdem = T0 if t < 0.5 else (T_MAX if reached is None else hold_T)
            else:
                vref = v
                lam = (pl.w / V.G * V.Rw - v) / max(v, 1.0)
                # ASSUMED-REBUILD traction control: torque factor falls linearly from 1 at 10 %
                # slip to 0 at 20 %, rate-limited recovery of 5 /s
                target = min(1.0, max(0.0, 1.0 - (lam - 0.10) / 0.10))
                tc = target if target < tc else min(target, tc + 5.0 * REF_EVERY)
                Tdem = T0 if t < 0.5 else T_MAX * tc
            idd, iqd, Teff = P.dq_ref(cm, Tdem, w_meas, Vdc=pm.Vdc)
        i_d = pl.id + rng.gauss(0.0, sigma_i)
        i_q = pl.iq + rng.gauss(0.0, sigma_i)
        we = pm.p * w_meas
        vcmd = ctrl.control(i_d, i_q, w_meas, pm.Vdc, idd, iqd)
        q.append(vcmd)
        vq_ = q[0]
        nxt = mod(vq_[0], vq_[1], pl.th + 1.5 * we * Ts, pm.Vdc)
        # load torque on the motor shaft
        if scen == "V3":
            mu_pk = 0.25 if 1.0 <= t < 1.3 else 0.6
            lam = (pl.w / V.G * V.Rw - v) / max(v, 1.0)
            Fx = mu_of(lam, mu_pk) * V.m * V.g / 2
            TL = Fx * V.Rw / V.G
            v += (Fx - road_force(V, v, 0.0)) / V.m * Ts
        else:
            TL = road_force(V, v_rigid, grade) * V.Rw / V.G
            lam = 0.0
        acc["T"] = acc["I"] = 0.0
        pl.advance(cur[0], cur[1], n_rec, rec, TL)
        cur = nxt
        out["T"].append(acc["T"] / n_rec)
        out["I"].append(acc["I"] / n_rec)
        out["Tref"].append(Teff)
        out["v"].append(v if scen == "V3" else pl.w / V.G * V.Rw)
        out["vref"].append(vref)
        out["alpha"].append(getattr(ctrl, "alpha", 1.0))
        out["lam"].append(lam)
        if not math.isfinite(pl.id) or abs(pl.id) + abs(pl.iq) > 1e4:
            return dict(name=name, scen=scen, seed=seed, div=1), None
    o = {k: np.asarray(x) for k, x in out.items()}
    o["t"] = np.arange(N) * Ts
    o["Ts"] = Ts
    return summarize(name, scen, seed, o, reached), o


def summarize(name, scen, seed, o, reached):
    Ts = o["Ts"]
    nf = int(round(1e-3 / Ts))
    Tf = movavg_centered(o["T"], nf)
    Ipa = movavg_centered(o["I"], 2)            # one PWM period = two updates
    n20 = int(round(20e-3 / Ts))
    # max of the reference over the preceding 20 ms
    from numpy.lib.stride_tricks import sliding_window_view
    pad = np.concatenate([np.full(n20 - 1, o["Tref"][0]), o["Tref"]])
    rmax = sliding_window_view(pad, n20).max(axis=1)
    ex = Tf - rmax
    if scen == "V1":                             # V1 trace sampled at 1 ms (as in Table 7)
        ex = ex[::nf]
    row = dict(name=name, scen=scen, seed=seed, div=0, Tov=float(ex[n20 // nf if scen == "V1" else n20:].max()),
               Ipk=float(Ipa.max()), Terms=float(np.sqrt(np.mean((Tf - o["Tref"]) ** 2))),
               busy=float(np.mean(o["alpha"] < 1.0) * 100), lam_pk=float(o["lam"].max() * 100))
    if scen == "V1":
        row["v_rmse_kmh"] = float(np.sqrt(np.mean((o["v"] - o["vref"]) ** 2)) * 3.6)
    if scen == "V2":
        row["t130"] = float(reached - 0.5) if reached is not None else float("nan")
    return row
