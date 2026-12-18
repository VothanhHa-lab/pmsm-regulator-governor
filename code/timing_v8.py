"""Host execution time per update of each controller (Table 9, v15 manuscript).
3 kHz, 8000 r/min, seed 231, step 88->220 N m. perf_counter_ns around control();
first 200 calls dropped. Output: results/v8/python_timing_v8.csv"""
import os, sys, time
import numpy as np, pandas as pd
sys.path.insert(0, os.path.dirname(__file__))
import params as P, oinf, experiments as E

def main():
    m = P.motor_at(3000, double=True)
    H, h, t = oinf.compute_set(m, 8000.0, m.Vdc / np.sqrt(3), P.IG * m.Imax)
    bank = {8000.0: (H, h, t)}
    rows = []
    for name in ['DCVR', 'One-step', 'Proposed', 'O-inf governor', 'Constrained MPC']:
        built = E.build(name, 3, bank, dict(Np=4, lam=1.0) if name == 'Constrained MPC' else None)
        ctrl = built[0]; orig = ctrl.control; ts = []
        def wrapped(*a, _o=orig, _ts=ts, **k):
            s = time.perf_counter_ns(); r = _o(*a, **k); _ts.append(time.perf_counter_ns() - s); return r
        ctrl.control = wrapped
        b0 = E.build; E.build = lambda *a, _c=built, **k: _c
        try:
            row, _ = E.step_job(dict(name=name, f=3, n=8000, seed=231))
        finally:
            E.build = b0
        x = np.array(ts[200:]) / 1e3
        rows.append(dict(controller=name, calls=len(ts), median_us=round(np.median(x), 2),
                         p99_us=round(np.percentile(x, 99), 2), overshoot_Nm=row.get('over'), oinf_rows=len(h)))
    out = os.path.join(os.path.dirname(__file__), '..', 'results', 'v8', 'python_timing_v8.csv')
    pd.DataFrame(rows).to_csv(out, index=False); print(pd.DataFrame(rows))

if __name__ == '__main__':
    main()
