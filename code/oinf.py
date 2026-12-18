"""O-infinity reference governor baseline after Jercic et al. [46] (Section IV-A).

Full closed-loop model of the DCVR (8) and the plant (6) with the one-update delay and
psi_f. Augmented state z = [i(k); v(k-1); e(k-1); r; 1] (9 entries, the last one carries
the back-EMF term w). With the reference held, z(k+1) = Phi z(k). Constrained outputs
(as in the proposed governor): v(k+t) and i(k+t+2), t >= 0, each inside an inscribed
32-gon of radius Vb (nominal DC voltage) and Ig. The maximal output admissible set is
computed offline after Gilbert and Tan [41]: constraints are added for t = 0, 1, ...
until every row of step t+1 is redundant (checked by linear programs); the steady-state
output of the held reference is tightened by 2 %. Sets are computed on 46 speeds from
500 to 12000 r/min; online the nearest speed is used and the largest alpha along the
segment r- + alpha (i* - r-) is a minimum over the rows.

ASSUMED-REBUILD: output choice (v and i(k+2)), tolerance of the redundancy test and
nearest-speed selection are not specified in the manuscript.
"""
import math
import os
import pickle

import numpy as np
from scipy.optimize import linprog

import params as P
from controllers import ModelCache, SQ3

NPOLY = 32
SPEEDS = np.linspace(500.0, 12000.0, 46)


def polygon(R):
    a = 2 * np.pi * np.arange(NPOLY) / NPOLY
    Nrm = np.stack([np.cos(a), np.sin(a)], axis=1)
    return Nrm, R * math.cos(np.pi / NPOLY) * np.ones(NPOLY)


def closed_loop(m, we, kz=P.KZ):
    mc = ModelCache(m)
    A, B, Bi = (np.array(x).reshape(2, 2) for x in mc.get(we))
    wv = np.array([0.0, -we * m.psi])
    n = 9
    Phi = np.zeros((n, n))
    I2 = np.eye(2)
    # i(k+1) = A i + B v(k-1) + B w
    Phi[0:2, 0:2] = A
    Phi[0:2, 2:4] = B
    Phi[0:2, 8] = B @ wv
    # v(k) = v(k-1) + kz Bi (r - i - A e1)
    Cv = np.zeros((2, n))
    Cv[:, 0:2] = -kz * Bi
    Cv[:, 2:4] = I2
    Cv[:, 4:6] = -kz * Bi @ A
    Cv[:, 6:8] = kz * Bi
    Phi[2:4, :] = Cv
    # e(k) = r - i
    Phi[4:6, 0:2] = -I2
    Phi[4:6, 6:8] = I2
    Phi[6:8, 6:8] = I2
    Phi[8, 8] = 1.0
    Ci = np.zeros((2, n))
    Ci[:, 0:2] = I2
    # steady state for held r: i = r, e = 0, v = Bi (I - A) r - w
    Vss = np.zeros((2, n))
    Vss[:, 6:8] = Bi @ (I2 - A)
    Vss[:, 8] = -wv
    return Phi, Cv, Ci, Vss


def compute_set(m, n_rpm, Vb, Ig, eps=0.02, tmax=400, tol=1e-6):
    we = m.p * n_rpm * 2 * np.pi / 60
    Phi, Cv, Ci, Vss = closed_loop(m, we)
    Nv, hv = polygon(Vb)
    Ni, hi = polygon(Ig)
    # steady-state rows, tightened by eps
    Hs = np.vstack([Nv @ Vss, Ni @ Ci])
    hs = np.concatenate([(1 - eps) * hv, (1 - eps) * hi])
    Phi2 = Phi @ Phi

    def rows_at(t):
        Pt = np.linalg.matrix_power(Phi, t)
        return np.vstack([Nv @ Cv @ Pt, Ni @ Ci @ Phi2 @ Pt]), np.concatenate([hv, hi])

    H, h = [Hs], [hs]
    for t in range(tmax):
        Ht, ht = rows_at(t)
        H.append(Ht)
        h.append(ht)
        Hn, hn = rows_at(t + 1)
        A_ub = np.vstack(H)
        b_ub = np.concatenate(h)
        # the constant state is fixed to 1
        bounds = [(None, None)] * 8 + [(1.0, 1.0)]
        redundant = True
        for row, lim in zip(Hn, hn):
            res = linprog(-row, A_ub=A_ub, b_ub=b_ub, bounds=bounds, method="highs")
            if res.status != 0 or -res.fun > lim + tol * max(1.0, lim):
                redundant = False
                break
        if redundant:
            return np.vstack(H), np.concatenate(h), t
    raise RuntimeError(f"O-inf did not terminate at {n_rpm} r/min")


def build_bank(m, path=None, speeds=SPEEDS):
    Vb = m.Vdc / SQ3
    Ig = P.IG * m.Imax
    bank = {}
    for n in speeds:
        H, h, t = compute_set(m, n, Vb, Ig)
        bank[float(n)] = (H, h, t)
    if path:
        with open(path, "wb") as f:
            pickle.dump(dict(Ts=m.Ts, bank=bank), f)
    return bank


def load_bank(path):
    with open(path, "rb") as f:
        return pickle.load(f)["bank"]


class OinfGovernor:
    def __init__(self, m, bank):
        if isinstance(bank, str):
            bank = load_bank(bank)
        self.m, self.bank = m, bank
        self.keys = np.array(sorted(bank))

    def alpha(self, w, i, vprev, e1, r_old, i_star):
        n = abs(w) * 60 / (2 * np.pi)
        key = float(self.keys[np.argmin(np.abs(self.keys - n))])
        H, h, _ = self.bank[key]
        z = np.array([i[0], i[1], vprev[0], vprev[1], e1[0], e1[1], r_old[0], r_old[1], 1.0])
        c = H @ z
        d = np.array([i_star[0] - r_old[0], i_star[1] - r_old[1]])
        g = H[:, 6:8] @ d
        held = bool((c > h + 1e-9).any())
        if held:
            return 0.0, True, len(h)
        pos = g > 1e-12
        al = 1.0
        if pos.any():
            al = min(1.0, float(((h[pos] - c[pos]) / g[pos]).min()))
        return max(0.0, al), False, len(h)
