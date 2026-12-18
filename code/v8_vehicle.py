"""v8 reference model, Table 7: vehicle scenarios V1-V3 for seven controllers.

Usage: python v8_vehicle.py OUTDIR [V1,V2,V3]   (OUTDIR holds oinf_bank_3kHz.pkl and v8_tuning.json)
Seeds 231-233 (V1: 231-232) as in the manuscript. Traces of seed 231 are saved for Fig. 7.
"""
import json
import os
import pickle
import sys
import time
from multiprocessing import Pool

import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from vehicle import run_vehicle  # noqa: E402

NAMES = ["DCVR", "Proposed", "Tightened", "O-inf governor", "Constrained MPC", "Conditioning AW",
         "Scheduled ramp"]
SPEEDS = (1500, 4000, 6000, 8000, 10000)


def _job(a):
    t0 = time.time()
    row, o = run_vehicle(a["name"], a["scen"], a["seed"], extra=a.get("extra"), oinf_bank=a.get("oinf_bank"))
    row["wall_s"] = time.time() - t0
    keep = None
    if o is not None and a["seed"] == 231:
        step = 6 if a["scen"] == "V1" else 1           # V1: keep every 6th update (1 ms)
        keep = {k: v[::step] for k, v in o.items() if k != "Ts"}
    return row, keep


def main(out):
    tun = json.load(open(os.path.join(out, "v8_tuning.json")))
    bank = os.path.join(out, "oinf_bank_3kHz.pkl")
    sched = (list(SPEEDS), [tun["sched_kA_s"][str(n)] * 1e3 for n in SPEEDS])
    jobs = []
    only = sys.argv[2].split(",") if len(sys.argv) > 2 else ["V1", "V2", "V3"]
    for scen, seeds in (("V1", (231, 232)), ("V2", (231, 232, 233)), ("V3", (231, 232, 233))):
        if scen not in only:
            continue
        for nm in NAMES:
            for s in seeds:
                a = dict(name=nm, scen=scen, seed=s)
                if nm == "Constrained MPC":
                    a["extra"] = dict(Np=tun["mpc"]["Np"], lam=tun["mpc"]["lam"])
                elif nm == "Scheduled ramp":
                    a["extra"] = dict(sched=sched)
                elif nm == "O-inf governor":
                    a["oinf_bank"] = bank
                jobs.append(a)
    jobs.sort(key=lambda a: a["scen"] != "V1")          # long V1 runs first
    t0 = time.time()
    with Pool(4) as p:
        res = p.map(_job, jobs, chunksize=1)
    df = pd.DataFrame([r for r, _ in res])
    tag = "" if len(only) == 3 else "_" + "".join(only)
    df.to_csv(os.path.join(out, f"v8_vehicle{tag}.csv"), index=False)
    traces = {(r["name"], r["scen"]): k for r, k in res if k is not None}
    with open(os.path.join(out, f"v8_vehicle_traces{tag}.pkl"), "wb") as f:
        pickle.dump(traces, f)
    print(f"{len(df)} runs, divergent {int(df['div'].sum())}, {time.time() - t0:.0f} s")


if __name__ == "__main__":
    main(sys.argv[1])
