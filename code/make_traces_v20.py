"""Seed-231 traces for Figs. 3, 5, 6 and 10 of the manuscript (v20 figure redraw).

Re-runs the archived v8 model (one-update delay, physical dead time) for:
  - torque steps 88 -> 220 N m at 8000 and 1500 r/min: DCVR, Proposed, Scheduled ramp, Constrained MPC
  - vehicle scenarios V1-V3, seed 231, same four controllers
  - design study (Fig. 3): one-step governor with Vg = 0.97, 1.0, 1.1 Vb at 8000 r/min and
    DCVR with kz = 0.15, 0.25, 0.5 at 1500 r/min, development seed 1
The run reproduces the archived metrics (v8_steps.csv, v8_vehicle_final.csv, design_study_v8.csv) exactly.

Usage: python make_traces_v20.py OUT.pkl [results_dir]
"""
import json
import os
import pickle
import sys
import time
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def job(a):
    from experiments import step_job
    from vehicle import run_vehicle
    t0 = time.time()
    if a["kind"] == "step":
        row, r = step_job(a["args"])
        keep = {k: v for k, v in r.items() if k in ("id", "iq", "Te", "t", "ctrl", "t_ctrl", "n_rec", "Ts")} if r else None
        return a["key"], row, keep, time.time() - t0
    row, o = run_vehicle(a["name"], a["scen"], 231, extra=a.get("extra"))
    step = 6 if a["scen"] == "V1" else 1            # V1 kept at 1 ms
    keep = {k: v[::step] for k, v in o.items() if k != "Ts"}
    return a["key"], row, keep, time.time() - t0


def main(out, res):
    tun = json.load(open(os.path.join(res, "v8_tuning.json")))
    speeds = (1500, 4000, 6000, 8000, 10000)
    sched = (list(speeds), [tun["sched_kA_s"][str(n)] * 1e3 for n in speeds])
    mpcx = dict(Np=tun["mpc"]["Np"], lam=tun["mpc"]["lam"])
    ex = lambda nm: mpcx if nm == "Constrained MPC" else (dict(sched=sched) if nm == "Scheduled ramp" else None)
    names = ["DCVR", "Proposed", "Scheduled ramp", "Constrained MPC"]
    jobs = [dict(kind="veh", key=("veh", nm, sc), name=nm, scen=sc, extra=ex(nm)) for sc in ("V1", "V2", "V3") for nm in names]
    for n in (8000, 1500):
        for nm in names:
            jobs.append(dict(kind="step", key=("step", nm, n), args=dict(name=nm, f=3, n=n, seed=231, delay=1,
                                                                         deadtime_ref="pwm", trace=True, extra=ex(nm))))
    for tag, vg in (("VgA", 0.97), ("VgB", 1.0), ("VgC", 1.1)):
        jobs.append(dict(kind="step", key=("design", tag), args=dict(name="One-step", f=3, n=8000, seed=1, delay=1,
                                                                     deadtime_ref="pwm", trace=True, extra=dict(vg=vg))))
    for tag, kz in (("KzA", 0.15), ("KzB", 0.25), ("KzC", 0.5)):
        jobs.append(dict(kind="step", key=("design", tag), args=dict(name="DCVR", f=3, n=1500, seed=1, delay=1,
                                                                     deadtime_ref="pwm", trace=True, extra=dict(kz=kz))))
    jobs.sort(key=lambda a: a.get("scen") != "V1")
    with Pool(min(12, os.cpu_count())) as p:
        res_ = p.map(job, jobs, chunksize=1)
    pickle.dump({k: (row, keep) for k, row, keep, _ in res_}, open(out, "wb"))
    for k, row, _, w in res_:
        print(k, round(w), {x: round(row[x], 2) for x in ("over", "ipk_avg", "t90", "Tov", "Ipk") if x in row})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, "..", "results", "v8"))
