"""Current controllers of Section III and the baselines of Section IV-A.

Interface: ctrl.reset(i0, w, Vdc) for a warm start at the steady state of i0, then
v = ctrl.control(i_d, i_q, w, Vdc, id_dem, iq_dem) once per update, returning the
dq voltage command v(k) after limiting. The simulation loop (simulate.py) applies it
with the configured computation delay and rotates it to the stator frame.

Equation numbers refer to the IEEE Access v7 manuscript.
"""
import math

import numpy as np
from scipy.linalg import expm

import params as P

SQ3 = math.sqrt(3.0)


class ModelCache:
    """ZOH model (6): i(k+1) = A i(k) + B [v(k) + w], A = exp(F Ts), B = F^-1 (A - I) G."""

    def __init__(self, m):
        self.m, self.cache = m, {}

    def get(self, we):
        key = round(we / 5.0)
        if key not in self.cache:
            m = self.m
            wk = key * 5.0
            F = np.array([[-m.Rs / m.Ld, wk * m.Lq / m.Ld], [-wk * m.Ld / m.Lq, -m.Rs / m.Lq]])
            G = np.diag([1.0 / m.Ld, 1.0 / m.Lq])
            A = expm(F * m.Ts)
            B = np.linalg.solve(F, A - np.eye(2)) @ G
            Bi = np.linalg.inv(B)
            self.cache[key] = (tuple(A.ravel()), tuple(B.ravel()), tuple(Bi.ravel()))
        return self.cache[key]


def mv(M, x, y):
    """2x2 matrix (row-major tuple) times vector."""
    return M[0] * x + M[1] * y, M[2] * x + M[3] * y


def largest_alpha(v0x, v0y, gx, gy, lim):
    """Proposition 1: largest alpha in [0, 1] with |v0 + alpha g| <= lim.
    Returns (alpha, held) where held=True means the bound is violated at alpha=0."""
    a2 = gx * gx + gy * gy
    a1 = v0x * gx + v0y * gy
    a0 = v0x * v0x + v0y * v0y - lim * lim
    if a0 + 2.0 * a1 + a2 <= 0.0:
        return 1.0, False
    if a0 >= 0.0:
        return 0.0, True
    if a2 <= 1e-300:
        return 1.0, False
    return min(1.0, max(0.0, (-a1 + math.sqrt(max(a1 * a1 - a2 * a0, 0.0))) / a2)), False


class DCVR:
    """Double-update discrete-domain current regulator (8) with the voltage loop (7)
    and optional reference shaping in front of it.

    mode: "none"   unmodified DCVR
          "rg1"    one-step governor, Proposition 1 (voltage only)
          "rgN"    proposed N-step governor (14), voltage and current limits
          "tight"  tightened N-step governor (constant back-off tV, tI)
          "hanus"  conditioning anti-windup [36]
          "dprio"  d-axis-priority anti-windup
          "ramp"   fixed reference ramp, slew in A/s
          "sched"  speed-scheduled ramp (log-linear interpolation of the table)
          "oinf"   O-infinity governor (sets from oinf.py)
    """

    SCHED = ([1500.0, 4000.0, 6000.0, 8000.0, 10000.0], [400e3, 140e3, 100e3, 120e3, 400e3])

    def __init__(self, m, mode="none", kz=P.KZ, N=P.N_GOV, vg=P.VG, ig=P.IG, tV=0.0, tI=0.0,
                 slew=None, oinf=None, kv=P.KV, pred="d1", sched=None):
        # pred: "d1" = one-update-delay predictor of the manuscript (Lemma 1, eq. 12);
        #       "d2" = predictor for the two-update computation delay (user decision 2026-12-17):
        #       i(k+1) = i(k) + kz [r(k-2) - i(k-2)]
        self.m, self.mode, self.kz, self.N, self.pred = m, mode, kz, N, pred
        self.vg, self.ig, self.tV, self.tI, self.slew, self.kv = vg, ig, tV, tI, slew, kv
        self.oinf = oinf
        if sched is not None:          # override of the ramp schedule (speeds, slopes in A/s)
            self.SCHED = (list(sched[0]), list(sched[1]))
        self.mc = ModelCache(m)
        self.alpha, self.hold, self.stall, self.scaled = 1.0, 0, 0, 0
        self.rows = 0

    # ------------------------------------------------------------------ set-up
    def reset(self, i0, w, Vdc):
        m = self.m
        we = m.p * w
        A, B, Bi = self.mc.get(we)
        # steady command of the model: v = B^-1 (I - A) i - w   (vss of (13))
        x = i0[0] - (A[0] * i0[0] + A[1] * i0[1])
        y = i0[1] - (A[2] * i0[0] + A[3] * i0[1])
        vx, vy = mv(Bi, x, y)
        self.vprev = (vx, vy + we * m.psi)
        self.vmag_u = math.hypot(*self.vprev)
        self.e1 = (0.0, 0.0)          # stored error e(k-1)
        self.r = tuple(i0)            # internal reference
        self.r1 = tuple(i0)           # r(k-1)
        self.i1 = tuple(i0)           # i(k-1)
        self.r2 = tuple(i0)           # r(k-2)
        self.i2 = tuple(i0)           # i(k-2)
        self.did = 0.0

    # ------------------------------------------------------------------ demand
    def demand(self, id_dem, iq_dem, Vdc):
        """Voltage loop (7) and clamp of the q-axis reference to the current circle."""
        m = self.m
        Vb = Vdc / SQ3
        self.did = min(0.0, self.did + self.kv * m.Ts * (P.V_THR * Vb - self.vmag_u))
        idr = max(-m.Imax, id_dem + self.did)
        iqm = math.sqrt(max(m.Imax ** 2 - idr * idr, 0.0))
        return idr, max(-iqm, min(iqm, iq_dem))

    # ------------------------------------------------------------------ governors
    def _predict(self, rx, ry, i_d, i_q, A, Bi):
        """Predicted commands v_hat_j (j=0..N-1) and currents i_hat_j (j=2..N+1) for a
        reference held at (rx, ry), Section III-F, from Lemma 1 (12) and (8)."""
        kz, N = self.kz, self.N
        e1x, e1y = self.e1
        # j = 0
        ex, ey = rx - i_d, ry - i_q
        ax, ay = mv(A, e1x, e1y)
        dx, dy = mv(Bi, ex - ax, ey - ay)
        vx, vy = self.vprev[0] + kz * dx, self.vprev[1] + kz * dy
        V = [(vx, vy)]
        if self.pred == "d2":
            return self._predict_d2(rx, ry, i_d, i_q, A, Bi, V, ex, ey, vx, vy)
        # currents: i_hat_0 = i(k), i_hat_1 = i(k) + kz [r(k-1) - i(k-1)]
        ip = (i_d, i_q)
        ic = (i_d + kz * (self.r1[0] - self.i1[0]), i_q + kz * (self.r1[1] - self.i1[1]))
        I = []
        epx, epy = ex, ey
        for j in range(1, N + 1):
            # v_hat_j uses e_hat_j = r - i_hat_j
            if j <= N - 1:
                ejx, ejy = rx - ic[0], ry - ic[1]
                ax, ay = mv(A, epx, epy)
                dx, dy = mv(Bi, ejx - ax, ejy - ay)
                vx, vy = vx + kz * dx, vy + kz * dy
                V.append((vx, vy))
                epx, epy = ejx, ejy
            nxt = (ic[0] + kz * (rx - ip[0]), ic[1] + kz * (ry - ip[1]))   # i_hat_{j+1}
            I.append(nxt)
            ip, ic = ic, nxt
        return V, I

    def _predict_d2(self, rx, ry, i_d, i_q, A, Bi, V, ex, ey, vx, vy):
        """Two-update delay: i_hat_1 = i + kz e(k-2), i_hat_2 = i_hat_1 + kz e(k-1),
        i_hat_{j+1} = i_hat_j + kz (r - i_hat_{j-2}) (j >= 2). Returns v_hat_0..N-1 and
        i_hat_3..i_hat_{N+2} (the currents that depend on the reference)."""
        kz, N = self.kz, self.N
        ih = [(i_d, i_q)]
        ih.append((i_d + kz * (self.r2[0] - self.i2[0]), i_q + kz * (self.r2[1] - self.i2[1])))
        ih.append((ih[1][0] + kz * (self.r1[0] - self.i1[0]), ih[1][1] + kz * (self.r1[1] - self.i1[1])))
        for j in range(2, N + 2):
            ih.append((ih[j][0] + kz * (rx - ih[j - 2][0]), ih[j][1] + kz * (ry - ih[j - 2][1])))
        epx, epy = ex, ey
        for j in range(1, N):
            ejx, ejy = rx - ih[j][0], ry - ih[j][1]
            ax, ay = mv(A, epx, epy)
            dx, dy = mv(Bi, ejx - ax, ejy - ay)
            vx, vy = vx + kz * dx, vy + kz * dy
            V.append((vx, vy))
            epx, epy = ejx, ejy
        return V, ih[3:N + 3]

    def _govern(self, idt, iqt, i_d, i_q, A, Bi, Vdc):
        m = self.m
        rx, ry = self.r
        gx, gy = idt - rx, iqt - ry
        Vb = Vdc / SQ3
        Vg, Ig = self.vg * Vb, self.ig * m.Imax
        if self.mode == "rg1":
            e1x, e1y = self.e1
            ax, ay = mv(A, e1x, e1y)
            dx, dy = mv(Bi, rx - i_d - ax, ry - i_q - ay)
            v0 = (self.vprev[0] + self.kz * dx, self.vprev[1] + self.kz * dy)
            g = mv(Bi, gx, gy)
            al, held = largest_alpha(v0[0], v0[1], self.kz * g[0], self.kz * g[1], Vg)
        else:
            V0, I0 = self._predict(rx, ry, i_d, i_q, A, Bi)
            V1, I1 = self._predict(idt, iqt, i_d, i_q, A, Bi)
            al, held = 1.0, False
            for j, (a, b) in enumerate(zip(V0, V1)):
                lim = Vg - (self.tV if j >= 1 else 0.0)
                aj, h = largest_alpha(a[0], a[1], b[0] - a[0], b[1] - a[1], lim)
                al, held = min(al, aj), held or h
            for a, b in zip(I0, I1):
                aj, h = largest_alpha(a[0], a[1], b[0] - a[0], b[1] - a[1], Ig - self.tI)
                al, held = min(al, aj), held or h
        if held:
            self.hold += 1
        if al <= 0.0:
            self.stall += 1
        self.alpha = al
        self.r = (rx + al * gx, ry + al * gy)
        return self.r

    def _ramp(self, idt, iqt, w):
        rx, ry = self.r
        dx, dy = idt - rx, iqt - ry
        if self.mode == "sched":
            n = abs(w) * 60.0 / (2 * math.pi)
            S = math.exp(float(np.interp(n, self.SCHED[0], np.log(self.SCHED[1]))))
        else:
            S = self.slew
        step = S * self.m.Ts
        mag = math.hypot(dx, dy)
        k = 1.0 if mag <= step else step / mag
        self.alpha = k
        self.r = (rx + k * dx, ry + k * dy)
        return self.r

    def _oinf(self, idt, iqt, i_d, i_q, w, Vdc):
        rx, ry = self.r
        al, held, rows = self.oinf.alpha(w, (i_d, i_q), self.vprev, self.e1, (rx, ry), (idt, iqt))
        self.rows = rows
        if held:
            self.hold += 1
        if al <= 0.0:
            self.stall += 1
        self.alpha = al
        self.r = (rx + al * (idt - rx), ry + al * (iqt - ry))
        return self.r

    # ------------------------------------------------------------------ update
    def control(self, i_d, i_q, w, Vdc, id_dem, iq_dem):
        m, kz = self.m, self.kz
        we = m.p * w
        A, B, Bi = self.mc.get(we)
        idt, iqt = self.demand(id_dem, iq_dem, Vdc)
        if self.mode in ("rg1", "rgN", "tight"):
            rx, ry = self._govern(idt, iqt, i_d, i_q, A, Bi, Vdc)
        elif self.mode in ("ramp", "sched"):
            rx, ry = self._ramp(idt, iqt, w)
        elif self.mode == "oinf":
            rx, ry = self._oinf(idt, iqt, i_d, i_q, w, Vdc)
        else:
            rx, ry = idt, iqt
            self.r = (rx, ry)
        ex, ey = rx - i_d, ry - i_q
        ax, ay = mv(A, *self.e1)
        dx, dy = mv(Bi, ex - ax, ey - ay)
        ux, uy = self.vprev[0] + kz * dx, self.vprev[1] + kz * dy      # (8)
        self.vmag_u = math.hypot(ux, uy)
        vmax = P.OVM * Vdc / SQ3
        vx, vy = ux, uy
        if self.vmag_u > vmax:
            self.scaled += 1
            if self.mode == "dprio":
                vx = max(-vmax, min(vmax, ux))
                vy = math.copysign(math.sqrt(max(vmax * vmax - vx * vx, 0.0)), uy)
            else:
                sc = vmax / self.vmag_u
                vx, vy = ux * sc, uy * sc
            if self.mode == "hanus":
                # realizable error e_r = A e(k-1) + B [v_sat(k) - v(k-1)] / kz
                bx, by = mv(B, (vx - self.vprev[0]) / kz, (vy - self.vprev[1]) / kz)
                ex, ey = ax + bx, ay + by
        self.e1 = (ex, ey)
        self.r2, self.i2 = self.r1, self.i1
        self.r1, self.i1 = (rx, ry), (i_d, i_q)
        self.vprev = (vx, vy)
        return vx, vy


class CVPI:
    """Complex-vector PI [13], one update per PWM period, bandwidth f_PWM/30,
    back-calculation anti-windup, overmodulation to 1.1 Vb and voltage loop (7).
    Gains as in the precursor code: Kp = L wc, Ki = L wc^2 / 5."""

    def __init__(self, m, fc, kv=P.KV):
        self.m, self.wc, self.kv = m, 2 * math.pi * fc, kv
        self.alpha = 1.0
        self.hold = self.stall = self.scaled = self.rows = 0

    def reset(self, i0, w, Vdc):
        m = self.m
        we = m.p * w
        vd0 = m.Rs * i0[0] - we * m.Lq * i0[1]
        vq0 = m.Rs * i0[1] + we * (m.Ld * i0[0] + m.psi)
        self.xd, self.xq = vd0, vq0 - we * m.psi
        self.vmag_u = math.hypot(vd0, vq0)
        self.did = 0.0
        self.r = tuple(i0)

    def control(self, i_d, i_q, w, Vdc, id_dem, iq_dem):
        m = self.m
        we = m.p * w
        Vb = Vdc / SQ3
        self.did = min(0.0, self.did + self.kv * m.Ts * (P.V_THR * Vb - self.vmag_u))
        idr = max(-m.Imax, id_dem + self.did)
        iqm = math.sqrt(max(m.Imax ** 2 - idr * idr, 0.0))
        iqr = max(-iqm, min(iqm, iq_dem))
        self.r = (idr, iqr)
        ed, eq = idr - i_d, iqr - i_q
        kpd, kpq = m.Ld * self.wc, m.Lq * self.wc
        kid, kiq = kpd * self.wc / 5.0, kpq * self.wc / 5.0
        ud = kpd * ed + self.xd
        uq = kpq * eq + self.xq + we * m.psi
        self.vmag_u = math.hypot(ud, uq)
        sc = min(1.0, P.OVM * Vb / max(self.vmag_u, 1e-9))
        if sc < 1.0:
            self.scaled += 1
        vd, vq = ud * sc, uq * sc
        self.xd += m.Ts * (kid * ed - we * kpq * eq + (vd - ud) * self.wc / 5.0)
        self.xq += m.Ts * (kiq * eq + we * kpd * ed + (vq - uq) * self.wc / 5.0)
        return vd, vq
