"""Switching-inverter IPMSM plant, Section II-A.

Two-level inverter simulated from its switching states, RK4 between switching edges
(and between logging points); dead time 2 us as an average phase-voltage error;
optional flux-linkage saturation model (5). Adapted from the precursor code
fcs_mpcc_ev/plant.py (author's group, 2026-11-01).
"""
import math

SQ3 = math.sqrt(3.0)
SQ3_2 = SQ3 / 2.0


class Plant:
    def __init__(self, m, w0, id0=0.0, iq0=0.0, th0=0.0, Isat=None, deadtime=2e-6,
                 J=None, Tload=None, t_pwm=None):
        """J=None holds the speed constant (step tests); otherwise dw/dt=(Te-TL)/J.
        t_pwm: PWM period used for the average dead-time error Vdc*td/t_pwm
        (default 2*Ts, the double-update case)."""
        self.m, self.Isat, self.deadtime = m, Isat, deadtime
        self.t_pwm = 2.0 * m.Ts if t_pwm is None else t_pwm
        self.id, self.iq, self.w, self.th = id0, iq0, w0, th0
        self.J, self.Tload = J, Tload
        self.Te = self.torque(id0, iq0)

    def sat(self, i_d, i_q):
        if not self.Isat:
            return 1.0
        return 1.0 / math.sqrt(1.0 + (i_d * i_d + i_q * i_q) / (self.Isat * self.Isat))

    def torque(self, i_d, i_q):
        m = self.m
        s = self.sat(i_d, i_q)
        return 1.5 * m.p * (m.psi * i_q + (m.Ld - m.Lq) * s * i_d * i_q)

    def phase_currents(self):
        c, s = math.cos(self.th), math.sin(self.th)
        ia = c * self.id - s * self.iq
        ib = s * self.id + c * self.iq
        return ia, -0.5 * ia + SQ3_2 * ib, -0.5 * ia - SQ3_2 * ib

    def _deriv(self, i_d, i_q, w, th, va, vb, TL):
        m = self.m
        c, s = math.cos(th), math.sin(th)
        vd = c * va + s * vb
        vq = -s * va + c * vb
        we = m.p * w
        if self.Isat:
            # (5): ld = psi + Ld s id, lq = Lq s iq; dl/dt = v - Rs i + we [lq, -ld];
            # di/dt = (dl/di)^-1 (...) with the incremental inductance matrix.
            k = 1.0 / (self.Isat * self.Isat)
            sa = 1.0 / math.sqrt(1.0 + (i_d * i_d + i_q * i_q) * k)
            sd, sq = -k * sa ** 3 * i_d, -k * sa ** 3 * i_q
            ld = m.psi + m.Ld * sa * i_d
            lq = m.Lq * sa * i_q
            L11 = m.Ld * (sa + i_d * sd)
            L12 = m.Ld * i_d * sq
            L21 = m.Lq * i_q * sd
            L22 = m.Lq * (sa + i_q * sq)
            r1 = vd - m.Rs * i_d + we * lq
            r2 = vq - m.Rs * i_q - we * ld
            det = L11 * L22 - L12 * L21
            did = (L22 * r1 - L12 * r2) / det
            diq = (L11 * r2 - L21 * r1) / det
        else:
            did = (vd - m.Rs * i_d + we * m.Lq * i_q) / m.Ld
            diq = (vq - m.Rs * i_q - we * m.Ld * i_d - we * m.psi) / m.Lq
        dw = 0.0
        if self.J is not None:
            dw = (self.torque(i_d, i_q) - TL) / self.J   # w is mechanical speed (rad/s)
        return did, diq, dw, we

    def _rk4(self, va, vb, h, TL):
        x = (self.id, self.iq, self.w, self.th)
        f = self._deriv
        k1 = f(*x, va, vb, TL)
        k2 = f(*(a + 0.5 * h * b for a, b in zip(x, k1)), va, vb, TL)
        k3 = f(*(a + 0.5 * h * b for a, b in zip(x, k2)), va, vb, TL)
        k4 = f(*(a + h * b for a, b in zip(x, k3)), va, vb, TL)
        self.id, self.iq, self.w, self.th = (
            a + h / 6.0 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4))

    def advance(self, on, off, n_rec, rec, TL=0.0):
        """Advance one update period. on/off: switch-on/off instants of the three upper
        devices within the period (values outside [0, Ts) mean no edge). rec(plant) is
        called at n_rec equally spaced points."""
        m = self.m
        T = m.Ts
        grid = [T * (j + 1) / n_rec for j in range(n_rec)]
        edges = sorted(set(grid + [t for t in (*on, *off) if 0.0 < t < T]))
        ic = self.phase_currents()
        # average dead-time error per phase: Vdc*td/T_pwm, sign opposite to the phase current
        dv = [-math.copysign(m.Vdc * self.deadtime / self.t_pwm, i) for i in ic]
        t0, g = 0.0, 0
        for t1 in edges:
            mid = 0.5 * (t0 + t1)
            Sa = 1.0 if on[0] <= mid < off[0] else 0.0
            Sb = 1.0 if on[1] <= mid < off[1] else 0.0
            Sc = 1.0 if on[2] <= mid < off[2] else 0.0
            ua = m.Vdc * (2 * Sa - Sb - Sc) / 3.0 + dv[0]
            ub = m.Vdc * (2 * Sb - Sa - Sc) / 3.0 + dv[1]
            uc = m.Vdc * (2 * Sc - Sa - Sb) / 3.0 + dv[2]
            va = (2 * ua - ub - uc) / 3.0
            vb = (ub - uc) / SQ3
            self._rk4(va, vb, t1 - t0, TL)
            t0 = t1
            if g < n_rec and t1 >= grid[g] - 1e-12:
                self.Te = self.torque(self.id, self.iq)
                rec(self)
                g += 1
