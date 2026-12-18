"""Main torque-step grid (Table 4, Fig. 5) on the evaluation seeds 231-240.

Two timing configurations are run:
  replica   : delay=2, dead time Vdc*td/Ts      (reproduces the manuscript's numbers)
  corrected : delay=1, dead time Vdc*td/T_pwm   (what the manuscript's text describes)
"""
import os
import sys
import time
from multiprocessing import Pool

import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from experiments import step_job  # noqa: E402

CONFIGS = {"replica": dict(delay=2, deadtime_ref="update"),
           "corrected": dict(delay=1, deadtime_ref="pwm")}
SPEEDS = (1500, 4000, 6000, 8000, 10000)
SEEDS = tuple(range(231, 241))


def _job(a):
    row, _ = step_job(a)
    return row


def run_jobs(jobs, out_csv, procs=4):
    t0 = time.time()
    with Pool(procs) as p:
        rows = p.map(_job, jobs, chunksize=4)
    df = pd.DataFrame(rows)
    df.to_csv(out_csv, index=False)
    print(f"{len(jobs)} runs -> {out_csv} in {time.time() - t0:.0f} s")
    return df


def main_jobs(names_f, configs=CONFIGS, speeds=SPEEDS, seeds=SEEDS, up_down=True):
    jobs = []
    for cfg, ck in configs.items():
        for name, f in names_f:
            for n in speeds:
                for up in ((True, False) if up_down else (True,)):
                    Ta, Tb = (88.0, 220.0) if up else (220.0, 88.0)
                    for s in seeds:
                        jobs.append(dict(name=name, f=f, n=n, Ta=Ta, Tb=Tb, seed=s, cfg=cfg, **ck))
    return jobs
