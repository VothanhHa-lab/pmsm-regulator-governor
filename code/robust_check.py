"""Numerical checks for Lemma 2 / Corollary 1 / Theorem 2' (robust extension of v7).
Reduced averaged model of the double-update DCVR + N-step governor (no PWM, no dead time).
Parameters from Table 2 of paper_ieee_access_v7. Run: python robust_check.py
"""
import numpy as np

def expm(M, terms=30):
    n = np.linalg.norm(M, 1); s = max(0, int(np.ceil(np.log2(n))) + 1) if n > 0 else 0
    X = M / 2**s; E = np.eye(len(M)); T = np.eye(len(M))
    for k in range(1, terms): T = T @ X / k; E = E + T
    for _ in range(s): E = E @ E
    return E

Ld, Lq, Rs, psi, p, Vdc, f = 80e-6, 160e-6, 10.1e-3, 0.1078, 3, 345.0, 3000.0
Ts = 1 / (2 * f); kz = 0.25; Vb = Vdc / np.sqrt(3); Vg = Vb; epsV = 0.05
Imax = 800; Ig = 1.05 * Imax; epsI = 1 - Imax / Ig; Emax = 2 * np.sqrt(2) * Ig
I2 = np.eye(2); Z2 = np.zeros((2, 2)); Phi = np.block([[Z2, I2], [-kz * I2, I2]])

def AB(Ld, Lq, Rs, we):
    F = np.array([[-Rs / Ld, we * Lq / Ld], [-we * Ld / Lq, -Rs / Lq]]); G = np.diag([1 / Ld, 1 / Lq])
    M = np.zeros((4, 4)); M[:2, :2] = F; M[:2, 2:] = np.eye(2); E = expm(M * Ts)
    return E[:2, :2], E[:2, 2:] @ G

def we_of(rpm): return rpm / 60 * 2 * np.pi * p

def Nstar(rpm, J=400):
    A, B = AB(Ld, Lq, Rs, we_of(rpm)); Bi = np.linalg.inv(B)
    CV = np.hstack([kz * Bi, -Bi @ (I2 - A)]); CI = np.hstack([-I2, Z2])
    nv, ni, P = [], [], np.eye(4)
    for j in range(J): nv.append(np.linalg.norm(CV @ P, 2)); ni.append(np.linalg.norm(CI @ P, 2)); P = Phi @ P
    nv, ni = np.array(nv), np.array(ni)
    for N in range(J - 1):
        if nv[N:].max() * Emax <= epsV * Vg and ni[N:].max() * Emax <= epsI * Ig: return N

def maps(rpm, dLd=0.0, dLq=0.0, dR=0.0, J=25):
    """Prediction-update maps on eps=[e(k), e(k-1), dv(k-1)] for held reference."""
    we = we_of(rpm); Ah, Bh = AB(Ld, Lq, Rs, we); At, Bt = AB(Ld*(1+dLd), Lq*(1+dLq), Rs*(1+dR), we)
    K = kz * np.linalg.inv(Bh)
    Psi = np.block([[At, Z2, -Bt], [I2, Z2, Z2], [K, -K @ Ah, I2]])
    Qe = [np.hstack([I2, Z2, Z2]), np.hstack([I2, -kz * I2, Z2])]
    for j in range(2, J + 2): Qe.append(Qe[-1] - kz * Qe[-2])
    Pv = [np.hstack([Z2, Z2, I2]) + K @ (Qe[0] - Ah @ np.hstack([Z2, I2, Z2]))]
    for j in range(1, J + 1): Pv.append(Pv[-1] + K @ (Qe[j] - Ah @ Qe[j - 1]))
    DV = [Pv[j - 1] @ Psi - Pv[j] for j in range(1, J + 1)]
    DI = [-(Qe[j - 1] @ Psi - Qe[j]) for j in range(1, J + 1)]
    return DV, DI, Psi

def coords(rpm, dLd, dLq, dR):
    we = we_of(rpm); At, Bt = AB(Ld*(1+dLd), Lq*(1+dLq), Rs*(1+dR), we)
    T = np.vstack([np.hstack([I2, Z2, Z2]), np.hstack([Z2, I2, Z2]), np.hstack([I2 - At, -kz * I2, Bt])])
    return T, np.linalg.inv(T)

def sigma_star(rpm, N):
    DV, DI, _ = maps(rpm, J=N + 1); T, Ti = coords(rpm, 0, 0, 0)
    A, B = AB(Ld, Lq, Rs, we_of(rpm)); Bi = np.linalg.inv(B)
    CV = np.hstack([kz * Bi, -Bi @ (I2 - A)]); CI = np.hstack([-I2, Z2])
    P = np.linalg.matrix_power(Phi, N); tv = ti = 0
    for j in range(600): tv = max(tv, np.linalg.norm(CV @ P, 2)); ti = max(ti, np.linalg.norm(CI @ P, 2)); P = Phi @ P
    cV = sum(np.linalg.norm((D @ Ti)[:, 4:], 2) for D in DV[:N]); cI = sum(np.linalg.norm((D @ Ti)[:, 4:], 2) for D in DI[:N])
    return min((epsV * Vg - tv * Emax) / cV, (epsI * Ig - ti * Emax) / cI)

def largest_alpha(a, b, L):
    a0 = a @ a - L * L; a1 = a @ b; a2 = b @ b
    if a0 > 0: return None
    if a0 + 2 * a1 + a2 <= 0: return 1.0
    return (-a1 + np.sqrt(max(a1 * a1 - a2 * a0, 0))) / a2

def op_points(rpm):
    A, B = AB(Ld, Lq, Rs, we_of(rpm)); Bi = np.linalg.inv(B); w = np.array([0, -we_of(rpm) * psi])
    best = low = None
    for idd in np.linspace(-800, 0, 321):
        for iq in np.linspace(0, 800, 321):
            i = np.array([idd, iq])
            if np.linalg.norm(i) > Imax or np.linalg.norm(Bi @ (I2 - A) @ i - w) > 0.95 * Vb: continue
            T = 1.5 * p * (psi * iq + (Ld - Lq) * idd * iq)
            if best is None or T > best[0]: best = (T, i)
            if 40 < T < 48 and (low is None or np.linalg.norm(i) < np.linalg.norm(low[1])): low = (T, i)
    return best, low

def simulate(rpm, OP, dLd=0, dLq=0, dR=0, dpsi=0, N=15, K=400):
    we = we_of(rpm); Ah, Bh = AB(Ld, Lq, Rs, we); At, Bt = AB(Ld*(1+dLd), Lq*(1+dLq), Rs*(1+dR), we)
    Kg = kz * np.linalg.inv(Bh); wt = np.array([0, -we * psi * (1 + dpsi)])
    (_, istar), (_, i0) = OP[rpm]
    vss = np.linalg.solve(Bt, (I2 - At) @ i0) - wt
    i = i0.copy(); i_last = i0.copy(); v_prev = vss.copy(); r_prev = i0.copy(); ep = r_prev - i_last
    smax = 0; nscale = 0; nI = 0
    for k in range(K):
        g = istar - r_prev
        ipred = [(i, np.zeros(2)), (i + kz * ep, np.zeros(2))]
        for j in range(N + 1):
            ipred.append((ipred[-1][0] + kz * (r_prev - ipred[-2][0]), ipred[-1][1] + kz * (g - ipred[-2][1])))
        vpred = [(v_prev + Kg @ ((r_prev - i) - Ah @ ep), Kg @ g)]
        for j in range(1, N):
            a = vpred[-1][0] + Kg @ ((r_prev - ipred[j][0]) - Ah @ (r_prev - ipred[j - 1][0]))
            b = vpred[-1][1] + Kg @ ((g - ipred[j][1]) - Ah @ (g - ipred[j - 1][1]))
            vpred.append((a, b))
        al = 1.0
        for (a, b), L in [(x, Vg) for x in vpred] + [(x, Ig) for x in ipred[2:N + 2]]:
            x = largest_alpha(a, b, L)
            if x is None: al = 0.0; break
            al = min(al, x)
        r = r_prev + al * g
        v = v_prev + Kg @ ((r - i) - Ah @ ep)
        if np.linalg.norm(v) > Vg + 1e-9: nscale += 1; v = v * Vg / np.linalg.norm(v)
        inext = At @ i + Bt @ (v_prev + wt)
        smax = max(smax, np.linalg.norm(inext - i - kz * ep))      # s(k) = i(k+1)-i(k)-kz e(k-1)
        if np.linalg.norm(inext) > Ig + 1e-9: nI += 1
        ep = r - i; i = inext; v_prev = v; r_prev = r
    return smax, nscale, nI, np.linalg.norm(r_prev - istar) < 1e-6

if __name__ == "__main__":
    print("N* :", {rpm: Nstar(rpm) for rpm in [1500, 4000, 8000, 10000]})
    mx = 0
    for rpm in [1500, 4000, 8000, 10000]:
        for c in [(0.2, -0.2, 0.5), (-0.3, 0.1, -0.5), (0.1, 0.1, 0)]:
            DV, DI, _ = maps(rpm, *c); T, Ti = coords(rpm, *c)
            mx = max(mx, max(np.linalg.norm((D @ Ti)[:, :4], 2) for D in DV + DI))
    print("Lemma 2 check, max norm of non-s block:", mx)
    for rpm in [1500, 8000, 10000]:
        print(rpm, "sigma*(N=11..40) max = %.2f A" % max(sigma_star(rpm, N) for N in range(11, 41)))
    OP = {rpm: op_points(rpm) for rpm in [8000, 10000]}
    for rpm in OP:
        for d in np.round(np.arange(-0.10, 0.101, 0.01), 2):
            print(rpm, "dL=%+.2f" % d, "max|s|=%.2f A, scaled=%d, |i|>Ig=%d, reached=%s" % simulate(rpm, OP, d, d))
        print(rpm, "dpsi=-0.10", simulate(rpm, OP, dpsi=-0.10))
        print(rpm, "dR=+0.50", simulate(rpm, OP, dR=0.5))
