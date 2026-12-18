"""Rerun every Tightened case with the measured back-off (tV = 0.91 V, tI = 4.53 A):
Table 4 (3 kHz, 5 speeds, up and down step), Table 6 (13 cases, 4000/6000/8000 r/min), vehicle V1-V3.
Usage: python v8_tight_rerun.py OUTDIR   (writes tight_steps.csv, tight_vehicle.csv to OUTDIR)
"""
import os, sys, time
from multiprocessing import Pool
import pandas as pd
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from experiments import step_job  # noqa: E402
from vehicle import run_vehicle  # noqa: E402
REF = dict(delay=1, deadtime_ref="pwm", cfg="v8")
SEEDS = tuple(range(231, 241))
CASES6 = ["Rs+50%", "L+20%", "L-20%", "L-30%", "Lq-20%", "psi-10%", "psi-15%", "psi+5%", "Hot", "Vdc-15%",
          "Sat3000", "Sat1500", "Sat800"]

def _step(a):
    return step_job(a)[0]

def _veh(a):
    t0 = time.time()
    row, _ = run_vehicle(a["name"], a["scen"], a["seed"])
    row["wall_s"] = time.time() - t0
    return row

def main(out):
    jobs = []
    for n in (1500, 4000, 6000, 8000, 10000):
        for Ta, Tb in ((88.0, 220.0), (220.0, 88.0)):
            jobs += [dict(name="Tightened", f=3, n=n, seed=s, Ta=Ta, Tb=Tb, case="Nominal", tag="T4", **REF) for s in SEEDS]
    for n in (4000, 6000, 8000):
        for c in CASES6:
            jobs += [dict(name="Tightened", f=3, n=n, seed=s, Ta=88.0, Tb=220.0, case=c, tag="T6", **REF) for s in SEEDS]
    vj = [dict(name="Tightened", scen=sc, seed=s) for sc, ss in (("V1", (231, 232)), ("V2", (231, 232, 233)), ("V3", (231, 232, 233))) for s in ss]
    t0 = time.time()
    with Pool(4) as p:
        vr = p.map_async(_veh, vj, chunksize=1)
        sr = p.map(_step, jobs, chunksize=4)
        vrows = vr.get()
    pd.DataFrame(sr).to_csv(os.path.join(out, "tight_steps.csv"), index=False)
    pd.DataFrame(vrows).to_csv(os.path.join(out, "tight_vehicle.csv"), index=False)
    print(f"{len(sr)} step runs, {len(vrows)} vehicle runs, {time.time() - t0:.0f} s")

if __name__ == "__main__":
    main(sys.argv[1])
