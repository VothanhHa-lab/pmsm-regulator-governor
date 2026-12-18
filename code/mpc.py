"""Constrained continuous-control-set MPC baseline (Section IV-A).

Model (6) including psi_f, double update, one-step delay compensation and the same
modulator. One voltage vector u is held over Np updates; cost
    sum_{j=2}^{Np+1} |i* - i_hat(k+j)|^2 + lam |u - v(k-1)|^2 / |B^-1|^2
subject to |u| <= Vb and |i_hat(k+j)| <= Ig. The two-dimensional convex problem is
solved exactly when the unconstrained optimum is feasible, and otherwise on a 0.5 deg
grid of every constraint boundary. Np = 4, lam = 0 (manuscript's tuned values).

ASSUMED-REBUILD: the reference passes through the same voltage loop (7), with |vu| the
magnitude of the unconstrained optimum; when no grid point is feasible the cheapest
point of the voltage circle is used (counted in `infeas`).
"""
import math

import numpy as np

import params as P
from controllers import ModelCache, SQ3

PHI = np.deg2rad(np.arange(0.0, 360.0, 0.5))
CIRC = np.stack([np.cos(PHI), np.sin(PHI)], axis=1)


class ConstrainedMPC:
    def __init__(self, m, Np=4, lam=0.0, ig=P.IG, kv=P.KV):
        self.m, self.Np, self.lam, self.ig, self.kv = m, Np, lam, ig, kv
        self.mc = ModelCache(m)
        self.alpha = 1.0
        self.hold = self.stall = self.scaled = self.rows = 0
        self.infeas = 0
        self._mats = {}

    def reset(self, i0, w, Vdc):
        m = self.m
        we = m.p * w
        A, B, Bi = self.mc.get(we)
        A, Bi = np.array(A).reshape(2, 2), np.array(Bi).reshape(2, 2)
        v = Bi @ ((np.eye(2) - A) @ np.asarray(i0)) + np.array([0.0, we * m.psi])
        self.vprev = (float(v[0]), float(v[1]))
        self.vmag_u = math.hypot(*self.vprev)
        self.did = 0.0
        self.r = tuple(i0)

    def _prediction(self, we):
        """M_j such that i_hat(k+1+j) = A^j i1 + S_j (u + w), j = 1..Np."""
        key = round(we / 5.0)
        if key not in self._mats:
            A, B, Bi = self.mc.get(we)
            A, B, Bi = (np.array(x).reshape(2, 2) for x in (A, B, Bi))
            Apow, S = [], []
            Aj, Sj = np.eye(2), np.zeros((2, 2))
            for _ in range(self.Np):
                Sj = A @ Sj + B
                Aj = A @ Aj
                Apow.append(Aj.copy())
                S.append(Sj.copy())
            self._mats[key] = (A, B, Bi, np.array(Apow), np.array(S), np.linalg.norm(Bi, 2))
        return self._mats[key]

    def control(self, i_d, i_q, w, Vdc, id_dem, iq_dem):
        m = self.m
        we = m.p * w
        Vb = Vdc / SQ3
        self.did = min(0.0, self.did + self.kv * m.Ts * (P.V_THR * Vb - self.vmag_u))
        idr = max(-m.Imax, id_dem + self.did)
        iqm = math.sqrt(max(m.Imax ** 2 - idr * idr, 0.0))
        iqr = max(-iqm, min(iqm, iq_dem))
        self.r = (idr, iqr)
        A, B, Bi, Apow, S, nBi = self._prediction(we)
        wv = np.array([0.0, -we * m.psi])
        i1 = A @ np.array([i_d, i_q]) + B @ (np.asarray(self.vprev) + wv)   # delay compensation
        c = Apow @ i1 + S @ wv                    # (Np, 2): i_hat(k+1+j) = c_j + S_j u
        istar = np.array([idr, iqr])
        H = np.einsum("jab,jac->bc", S, S)
        b = np.einsum("jab,ja->b", S, istar - c)
        uprev = np.asarray(self.vprev)
        if self.lam > 0:
            wl = self.lam / nBi ** 2
            H = H + wl * np.eye(2)
            b = b + wl * uprev
        u = np.linalg.solve(H, b)
        self.vmag_u = float(np.hypot(*u))
        Ig = self.ig * m.Imax

        def feasible(U):
            ok = np.hypot(U[:, 0], U[:, 1]) <= Vb * (1 + 1e-9)
            I = c[None, :, :] + np.einsum("jab,nb->nja", S, U)
            return ok & (np.hypot(I[..., 0], I[..., 1]) <= Ig * (1 + 1e-9)).all(axis=1)

        def cost(U):
            I = c[None, :, :] + np.einsum("jab,nb->nja", S, U)
            J = ((istar[None, None, :] - I) ** 2).sum(axis=(1, 2))
            if self.lam > 0:
                J = J + self.lam / nBi ** 2 * ((U - uprev) ** 2).sum(axis=1)
            return J

        if feasible(u[None, :])[0]:
            ub = u
        else:
            self.scaled += 1
            cands = [Vb * CIRC]
            for j in range(self.Np):
                Sinv = np.linalg.inv(S[j])
                cands.append((Ig * CIRC - c[j][None, :]) @ Sinv.T)
            U = np.vstack(cands)
            ok = feasible(U)
            if ok.any():
                Uf = U[ok]
                ub = Uf[np.argmin(cost(Uf))]
            else:
                self.infeas += 1
                Uc = Vb * CIRC
                ub = Uc[np.argmin(cost(Uc))]
        self.vprev = (float(ub[0]), float(ub[1]))
        return self.vprev
