"""v8 reference model (one-update delay, physical dead time), stage 2: Tables 4, 5 and 6.

Usage: python v8_stage2.py OUTDIR      (OUTDIR holds oinf_bank_3kHz.pkl and v8_tuning.json from stage 1)
Evaluation seeds 231-240 as in the manuscript.
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from experiments import step_job  # noqa: E402

REF = dict(delay=1, deadtime_ref="pwm", cfg="v8")
SEEDS = tuple(range(231, 241))
SPEEDS = (1500, 4000, 6000, 8000, 10000)
T4 = ["DCVR", "Proposed", "One-step", "Tightened", "Conditioning AW", "d-priority AW", "Ramp 120 kA/s",
      "Ramp 400 kA/s", "Scheduled ramp", "O-inf governor", "CVPI", "Constrained MPC"]
T5 = ["Proposed", "Scheduled ramp", "Constrained MPC", "DCVR"]
T6 = ["DCVR", "Proposed", "Tightened", "O-inf governor", "Constrained MPC", "Scheduled ramp", "CVPI",
      "Conditioning AW"]
CASES6 = ["Rs+50%", "L+20%", "L-20%", "L-30%", "Lq-20%", "psi-10%", "psi-15%", "psi+5%", "Hot", "Vdc-15%",
          "Sat3000", "Sat1500", "Sat800"]


def _row(a):
    return step_job(a)[0]


def main(out):
    tun = json.load(open(os.path.join(out, "v8_tuning.json")))
    bank = os.path.join(out, "oinf_bank_3kHz.pkl")
    sched = (list(SPEEDS), [tun["sched_kA_s"][str(n)] * 1e3 for n in SPEEDS])

    def job(name, n, seed, table, f=3, Ta=88.0, Tb=220.0, case="Nominal"):
        a = dict(name=name, f=f, n=n, seed=seed, Ta=Ta, Tb=Tb, case=case, tag=table, **REF)
        if name == "Constrained MPC":
            a["extra"] = dict(Np=tun["mpc"]["Np"], lam=tun["mpc"]["lam"])
        elif name == "Scheduled ramp":
            a["extra"] = dict(sched=sched)
        elif name == "O-inf governor":
            a["oinf_bank"] = bank
        return a

    jobs = []
    for nm in T4:
        for n in SPEEDS:
            for Ta, Tb in ((88.0, 220.0), (220.0, 88.0)):
                jobs += [job(nm, n, s, "T4", Ta=Ta, Tb=Tb) for s in SEEDS]
    for nm in ("DCVR", "Proposed"):
        for f in (2, 5):
            for n in SPEEDS:
                jobs += [job(nm, n, s, "T4f", f=f) for s in SEEDS]
    for nm in T5:
        for n in (3000, 5000, 7000, 9000):
            jobs += [job(nm, n, s, "T5") for s in SEEDS]
        for n in (4000, 6000, 8000):
            for Ta, Tb in ((40.0, 120.0), (150.0, 300.0)):
                jobs += [job(nm, n, s, "T5", Ta=Ta, Tb=Tb) for s in SEEDS]
    for nm in T6:
        for n in (4000, 6000, 8000):
            for cs in CASES6:
                jobs += [job(nm, n, s, "T6", case=cs) for s in SEEDS]
    print(f"{len(jobs)} runs", flush=True)
    t0 = time.time()
    with Pool(4) as p:
        rows = []
        for i, r in enumerate(p.imap(_row, jobs, chunksize=8)):
            rows.append(r)
            if (i + 1) % 1000 == 0:
                print(f"{i + 1} done, {time.time() - t0:.0f} s", flush=True)
    df = pd.DataFrame(rows)
    df.to_csv(os.path.join(out, "v8_steps.csv"), index=False)
    print(f"saved {len(df)} rows, divergent {int(df['div'].sum())}, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main(sys.argv[1])
