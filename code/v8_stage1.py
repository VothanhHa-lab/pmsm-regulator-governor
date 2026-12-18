"""v8 reference model (one-update delay, physical dead time), stage 1:
O-inf bank and retuning of the constrained MPC and the scheduled ramp on development seeds.

Usage: python v8_stage1.py OUTDIR
Development seeds 1-3, as stated in the manuscript (Section IV-A: 'Seeds 1--3 were used for design and for tuning').
Use --skip-bank to reuse an existing oinf_bank_3kHz.pkl.
Criterion (manuscript, Section IV-A): mean of overshoot/(10 N m) + t90/(1 ms), upward step 88->220 N m.
MPC: over the five speeds jointly. Ramp schedule: per speed (one slope per table entry).
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import params as P  # noqa: E402
import oinf  # noqa: E402
from experiments import step_job  # noqa: E402

REF = dict(delay=1, deadtime_ref="pwm", cfg="v8")
SPEEDS = (1500, 4000, 6000, 8000, 10000)
DEV = (1, 2, 3)


def _set(n):
    m = P.motor_at(3000)
    return float(n), oinf.compute_set(m, n, m.Vdc / np.sqrt(3), P.IG * m.Imax)


def _row(a):
    return step_job(a)[0]


def main(out):
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    if "--skip-bank" not in sys.argv:
        with Pool(4) as p:
            bank = dict(p.map(_set, oinf.SPEEDS))
        import pickle
        with open(os.path.join(out, "oinf_bank_3kHz.pkl"), "wb") as f:
            pickle.dump(dict(Ts=P.motor_at(3000).Ts, bank=bank), f)
        rows = [len(v[1]) for v in bank.values()]
        print(f"O-inf bank: {len(bank)} speeds, rows {min(rows)}-{max(rows)}, {time.time() - t0:.0f} s", flush=True)

    jobs = []
    for Np in (1, 2, 4, 8):
        for lam in (0.0, 0.01, 0.05, 0.2, 1.0):
            for n in SPEEDS:
                for s in DEV:
                    jobs.append(dict(name="Constrained MPC", f=3, n=n, seed=s, tag=f"mpc_{Np}_{lam}",
                                     extra=dict(Np=Np, lam=lam), **REF))
    for S in (40, 60, 80, 100, 120, 140, 200, 300, 400, 600, 800):
        for n in SPEEDS:
            for s in DEV:
                jobs.append(dict(name="Ramp 120 kA/s", f=3, n=n, seed=s, tag=f"ramp_{S}",
                                 extra=dict(slew=S * 1e3), **REF))
    t1 = time.time()
    with Pool(4) as p:
        df = pd.DataFrame(p.map(_row, jobs, chunksize=4))
    df.to_csv(os.path.join(out, "dev_tuning.csv"), index=False)
    print(f"tuning runs: {len(df)}, divergent {int(df['div'].sum())}, {time.time() - t1:.0f} s", flush=True)
    ok = df[df["div"] == 0].copy()
    ok["J"] = ok["over"] / 10.0 + ok["t90"]
    mp = ok[ok.tag.str.startswith("mpc")].groupby("tag")["J"].mean().sort_values()
    rp = ok[ok.tag.str.startswith("ramp")].groupby(["n", "tag"])["J"].mean().reset_index()
    best_ramp = {int(n): float(g.loc[g["J"].idxmin(), "tag"].split("_")[1]) for n, g in rp.groupby("n")}
    Np, lam = mp.index[0].split("_")[1:]
    choice = dict(mpc=dict(Np=int(Np), lam=float(lam), J=float(mp.iloc[0])),
                  sched_kA_s=best_ramp, dev_seeds=list(DEV))
    with open(os.path.join(out, "v8_tuning.json"), "w") as f:
        json.dump(choice, f, indent=1)
    print("MPC ranking (top 5):\n", mp.head().round(3).to_string())
    print("ramp schedule:", best_ramp)


if __name__ == "__main__":
    main(sys.argv[1])
