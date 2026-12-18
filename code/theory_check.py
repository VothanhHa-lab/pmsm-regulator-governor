"""Numerical checks of Lemma 1, the tail index N* (15) and Theorem 1 (Section III-F)
on the nominal discrete model (6) with the one-update delay of Assumption 1."""
import math

import numpy as np

import params as P
from controllers import DCVR, ModelCache, SQ3


def tail_index(m, n_rpm, kz=P.KZ, vg=P.VG, ig=P.IG, jmax=400):
    """N* of (15) with the spectral norm; eps_V = 1 - 0.95, eps_I = 1 - 1/1.05."""
    we = m.p * n_rpm * 2 * math.pi / 60
    A, B, Bi = (np.array(x).reshape(2, 2) for x in ModelCache(m).get(we))
    I2, Z2 = np.eye(2), np.zeros((2, 2))
    Phi = np.block([[Z2, I2], [-kz * I2, I2]])
    CV = np.hstack([kz * Bi, -Bi @ (I2 - A)])
    CI = np.hstack([-I2, Z2])
    Vg = vg * m.Vdc / SQ3
    Ig = ig * m.Imax
    epsV, epsI = 1 - P.V_THR, 1 - 1 / ig
    Emax = 2 * math.sqrt(2) * Ig
    nv, ni = [], []
    Pj = np.eye(4)
    for _ in range(jmax):
        nv.append(np.linalg.norm(CV @ Pj, 2))
        ni.append(np.linalg.norm(CI @ Pj, 2))
        Pj = Phi @ Pj
    nv, ni = np.array(nv), np.array(ni)
    supv = np.maximum.accumulate(nv[::-1])[::-1]   # sup_{j>=N}
    supi = np.maximum.accumulate(ni[::-1])[::-1]
    ok = (supv * Emax <= epsV * Vg) & (supi * Emax <= epsI * Ig)
    return int(np.argmax(ok)) if ok.any() else None


def nominal_step(m, n_rpm, Ta, Tb, N, mode="rgN", steps=400):
    """Nominal discrete model, no noise, constant demand (Assumptions 1 and 2).
    Returns max |v|/Vb, max |i(k+2)|/Ig, whether r reached i*, and s(k) residual."""
    w = n_rpm * 2 * math.pi / 60
    we = m.p * w
    A, B, Bi = (np.array(x).reshape(2, 2) for x in ModelCache(m).get(we))
    wv = np.array([0.0, -we * m.psi])
    ida, iqa, _ = P.dq_ref(m, Ta, w)
    idb, iqb, _ = P.dq_ref(m, Tb, w)
    c = DCVR(m, mode=mode, N=N)
    c.reset((ida, iqa), w, m.Vdc)
    c.kv = 0.0                      # constant demand: no voltage loop
    i = np.array([ida, iqa])
    vapp = np.array(c.vprev)        # v(k-1), acting on [k, k+1)
    Vb, Ig = m.Vdc / SQ3, P.IG * m.Imax
    vmax, imax = 0.0, 0.0
    for k in range(steps):
        v = np.array(c.control(i[0], i[1], w, m.Vdc, idb, iqb))
        vmax = max(vmax, math.hypot(*(np.array([c.vmag_u, 0.0]))))
        i = A @ i + B @ (vapp + wv)
        vapp = v
        if k >= 1:
            imax = max(imax, float(np.hypot(*i)))
    reached = math.hypot(c.r[0] - idb, c.r[1] - iqb) < 1e-6
    return vmax / Vb, imax / Ig, reached, c.scaled


def random_steps(m, n_runs=300, seed=0, N=11):
    rng = np.random.default_rng(seed)
    res = []
    for _ in range(n_runs):
        n = rng.uniform(4000, 10000)
        Ta, Tb = rng.uniform(0, P.T_PEAK, 2)
        res.append(nominal_step(m, n, Ta, Tb, N))
    return np.array(res, dtype=float)
