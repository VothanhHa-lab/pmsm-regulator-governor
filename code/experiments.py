"""Controller factory and the torque-step job of Section IV-B."""
import math
from dataclasses import replace

import numpy as np

import params as P
from controllers import CVPI, DCVR
from simulate import run, step_metrics

# name -> (kind, PWM kHz)
CONTROLLERS = {
    "DCVR": dict(mode="none"),
    "Proposed": dict(mode="rgN"),
    "One-step": dict(mode="rg1"),
    "Tightened": dict(mode="tight", tV=P.TV_TIGHT, tI=P.TI_TIGHT),
    "Tightened (v7 back-off)": dict(mode="tight", tV=P.TV_TIGHT_V7, tI=P.TI_TIGHT_V7),
    # two-update-delay predictor (user decision 2026-12-17), tail index N* = 21
    "Proposed d2": dict(mode="rgN", pred="d2", N=21),
    "Tightened d2": dict(mode="tight", tV=P.TV_TIGHT, tI=P.TI_TIGHT, pred="d2", N=21),
    "Conditioning AW": dict(mode="hanus"),
    "d-priority AW": dict(mode="dprio"),
    "Ramp 120 kA/s": dict(mode="ramp", slew=120e3),
    "Ramp 400 kA/s": dict(mode="ramp", slew=400e3),
    "Scheduled ramp": dict(mode="sched"),
    "O-inf governor": dict(mode="oinf"),
    "CVPI": None,
    "Constrained MPC": None,
}


def build(name, f_khz, oinf_bank=None, extra=None):
    """Return (controller, controller model, double-update flag)."""
    f = f_khz * 1e3
    if name == "CVPI":
        m = P.motor_at(f, double=False)
        return CVPI(m, fc=f / 30.0), m, False
    m = P.motor_at(f, double=True)
    if name == "Constrained MPC":
        from mpc import ConstrainedMPC
        return ConstrainedMPC(m, **(extra or {})), m, True
    kw = dict(CONTROLLERS[name]) if name in CONTROLLERS else {}
    kw.update(extra or {})
    if name == "O-inf governor":
        from oinf import OinfGovernor
        kw["oinf"] = OinfGovernor(m, oinf_bank)
    return DCVR(m, **kw), m, True


def step_job(args):
    """One torque step at constant speed. args: dict with name, f, n, Ta, Tb, case, seed,
    delay, and optional trace=True."""
    a = dict(args)
    name, f, n, case, seed = a["name"], a["f"], a["n"], a.get("case", "Nominal"), a["seed"]
    Ta, Tb, delay = a.get("Ta", 88.0), a.get("Tb", 220.0), a.get("delay", 1)
    ctrl, cm, double = build(name, f, a.get("oinf_bank"), a.get("extra"))
    pm, Isat = P.plant_case(replace(cm), case)
    w = P.rpm2rad(n)
    # reference generator uses the controller model and the measured DC voltage
    ida, iqa, _ = P.dq_ref(cm, Ta, w, Vdc=pm.Vdc)
    idb, iqb, Tb_eff = P.dq_ref(cm, Tb, w, Vdc=pm.Vdc)
    ts = 0.1
    base = {k: a[k] for k in ("name", "f", "n", "seed", "cfg", "tag") if k in a}
    base.update(case=case, Ta=Ta, Tb=Tb, Tb_eff=Tb_eff, delay=delay, dtref=a.get("deadtime_ref", "pwm"),
                idr_end=idb, iqr_end=iqb)
    try:
        r = run(ctrl, pm, cm, 0.2, lambda t: (idb, iqb) if t >= ts else (ida, iqa), w, (ida, iqa),
                seed=seed, Isat=Isat, delay=delay, double=double, log_ctrl=a.get("trace", False),
                deadtime_ref=a.get("deadtime_ref", "pwm"))
    except (FloatingPointError, ZeroDivisionError, OverflowError, ValueError):
        return dict(base, div=1), None
    if np.hypot(r["id"], r["iq"]).max() > 5000:
        return dict(base, div=1), None
    met = step_metrics(r, ts, P.te_model(cm, idb, iqb))
    row = dict(base, div=0, **met, hold=r["hold"], stall=r["stall"], scaled=r["scaled"], rows=r["rows"])
    return row, (r if a.get("trace") else None)
