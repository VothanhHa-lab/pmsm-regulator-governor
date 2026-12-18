"""Simulation loop, modulator and step-test metrics (Sections II-A, III-C, IV-B)."""
import math
import random
from collections import deque

import numpy as np

import params as P
from plant import Plant

SQ3_2 = math.sqrt(3.0) / 2.0


def duties(vd, vq, th, Vdc):
    """Carrier-based modulation with min-max zero-sequence injection."""
    c, s = math.cos(th), math.sin(th)
    va = c * vd - s * vq
    vb = s * vd + c * vq
    u = (va, -0.5 * va + SQ3_2 * vb, -0.5 * va - SQ3_2 * vb)
    v0 = -0.5 * (max(u) + min(u))
    return [min(1.0, max(0.0, 0.5 + (x + v0) / Vdc)) for x in u]


class Modulator:
    """double=True: two updates per PWM period, new duty at each carrier peak and valley
    (half period Ts); the odd half switches on at (1-d)Ts, the even half off at d Ts.
    double=False: one update per period Ts, centred pulse."""

    def __init__(self, Ts, double=True):
        self.Ts, self.double, self.phase, self.edges = Ts, double, 0, 0
        self.last = None

    def __call__(self, vd, vq, th, Vdc):
        d = duties(vd, vq, th, Vdc)
        T = self.Ts
        if self.double:
            self.phase ^= 1
            if self.phase:
                e = (tuple((1 - x) * T for x in d), (2 * T,) * 3)
            else:
                e = ((0.0,) * 3, tuple(x * T for x in d))
            self.edges += sum(1 for x in d if 0.0 < x < 1.0)
            return e
        self.edges += sum(2 for x in d if 0.0 < x < 1.0)
        return tuple((1 - x) * T / 2 for x in d), tuple((1 + x) * T / 2 for x in d)


def run(ctrl, plant_m, ctrl_m, dur, demand_fn, w0, i0, seed=0, Isat=None, delay=1,
        double=True, n_rec=None, sigma_i=P.SIGMA_I, sigma_w=P.SIGMA_W, log_ctrl=False,
        deadtime_ref="pwm"):
    """Constant-speed run. demand_fn(t) -> (id*, iq*) from the reference generator.

    delay: number of updates between the computation of v(k) and the update interval in
    which it acts. delay=1 is the manuscript's Assumption 1 (v(k) acts on [k+1, k+2)).
    delay=2 reproduces the timing of the precursor code fcs_mpcc_ev (see README).
    """
    rng = random.Random(seed)
    Ts = ctrl_m.Ts
    if n_rec is None:
        n_rec = max(4, int(round(Ts / 12.5e-6)))
    # deadtime_ref="pwm": average error Vdc*td/T_pwm (physical);
    # "update": Vdc*td/Ts as in the precursor code (doubles the error with double update)
    t_ref = (2 * Ts if double else Ts) if deadtime_ref == "pwm" else Ts
    pl = Plant(plant_m, w0, id0=i0[0], iq0=i0[1], Isat=Isat, t_pwm=t_ref)
    mod = Modulator(Ts, double)
    ctrl.reset(i0, w0, plant_m.Vdc)
    we0 = plant_m.p * w0
    q = deque([ctrl.vprev if hasattr(ctrl, "vprev") else (0.0, 0.0)] * delay, maxlen=delay)
    # warm start: the modulator already applies the steady command
    v_ss = ctrl.vprev if hasattr(ctrl, "vprev") else (
        plant_m.Rs * i0[0] - we0 * plant_m.Lq * i0[1], plant_m.Rs * i0[1] + we0 * (plant_m.Ld * i0[0] + plant_m.psi))
    cur = mod(v_ss[0], v_ss[1], pl.th + 0.5 * we0 * Ts, plant_m.Vdc)
    N = int(round(dur / Ts))
    log = {k: [] for k in ("id", "iq", "Te")}

    def rec(p):
        log["id"].append(p.id)
        log["iq"].append(p.iq)
        log["Te"].append(p.Te)

    cl = {k: [] for k in ("alpha", "vmag", "rd", "rq", "idr", "iqr")} if log_ctrl else None
    for k in range(N):
        t = k * Ts
        i_d = pl.id + rng.gauss(0.0, sigma_i)
        i_q = pl.iq + rng.gauss(0.0, sigma_i)
        w = pl.w + rng.gauss(0.0, sigma_w)
        th = pl.th
        we = plant_m.p * w
        idd, iqd = demand_fn(t)
        v = ctrl.control(i_d, i_q, w, plant_m.Vdc, idd, iqd)
        q.append(v)
        vm = q[0]
        nxt = mod(vm[0], vm[1], th + 1.5 * we * Ts, plant_m.Vdc)
        pl.advance(cur[0], cur[1], n_rec, rec)
        cur = nxt
        if cl is not None:
            cl["alpha"].append(ctrl.alpha)
            cl["vmag"].append(ctrl.vmag_u)
            cl["rd"].append(ctrl.r[0]); cl["rq"].append(ctrl.r[1])
            cl["idr"].append(idd); cl["iqr"].append(iqd)
        if abs(pl.id) + abs(pl.iq) > 1e4 or not math.isfinite(pl.id):
            raise FloatingPointError("divergent")
    out = {k: np.asarray(v) for k, v in log.items()}
    out["t"] = (np.arange(len(out["Te"])) + 1) * Ts / n_rec
    out["n_rec"], out["Ts"], out["double"] = n_rec, Ts, double
    out["fsw"] = mod.edges / (2.0 * 3.0 * dur)
    if cl is not None:
        out["ctrl"] = {k: np.asarray(v) for k, v in cl.items()}
        out["t_ctrl"] = np.arange(N) * Ts
    for k in ("hold", "stall", "scaled", "rows"):
        out[k] = getattr(ctrl, k, 0)
    return out


def movavg_centered(x, n):
    if n <= 1:
        return x
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def step_metrics(r, ts, T_dem, t_pre=(0.08, 0.099), t_late=(0.17, 0.199), filt=1e-3):
    """Section IV-B: rise time t90 and overshoot on torque filtered over 1 ms (centred
    moving average), relative to the mean steady torque after the step; peak of |i|
    averaged over one PWM period; steady torque error relative to the demand."""
    t, Te = r["t"], r["Te"]
    dt = t[1] - t[0]
    y = movavg_centered(Te, int(round(filt / dt)))
    pre = (t > t_pre[0]) & (t < t_pre[1])
    late = (t > t_late[0]) & (t < t_late[1])
    post = (t > ts) & (t < t_late[1])
    T0, T1 = Te[pre].mean(), Te[late].mean()
    sg = 1.0 if T1 >= T0 else -1.0
    k = np.where(post & (sg * y >= sg * (T0 + 0.9 * (T1 - T0))))[0]
    t90 = (t[k[0]] - ts) * 1e3 if len(k) else np.nan
    over = float(max(0.0, (sg * (y[post] - T1)).max()))
    imag = np.hypot(r["id"], r["iq"])
    n_per = int(round((2 if r["double"] else 1) * r["n_rec"]))
    iavg = movavg_centered(imag, n_per)
    return dict(t90=float(t90), over=over, ipk=float(imag[post].max()), ipk_avg=float(iavg[post].max()),
                Tss=float(T1), T0=float(T0), Tstd=float(Te[late].std()),
                Terr=float(abs(T1 - T_dem) / abs(T_dem) * 100.0), fsw=float(r["fsw"] / 1e3))
