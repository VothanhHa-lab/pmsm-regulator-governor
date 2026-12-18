function [idr, iqr, Teff] = dq_ref(P, T, wm, Vdc)
%DQ_REF Reference generator, Section III-B: smallest |i| meeting torque (4), |i|<=Imax,
%   steady voltage <= 0.95 Vdc/sqrt(3) (measured Vdc) and the peak power limit.
if nargin < 4, Vdc = P.Vdc; end
sgn = sign(T); if sgn == 0, sgn = 1; end
T = abs(T);
if abs(wm) > 1, T = min(T, P.Ppeak/abs(wm)); end
we = P.p*abs(wm); vlim = P.v_thr*Vdc/sqrt(3);
idg = linspace(-P.Imax, 0, 241);
den = 1.5*P.p*(P.psi + (P.Ld-P.Lq)*idg);
for it = 1:200
    iq = T./den; mag = hypot(idg, iq);
    vd = P.Rs*idg - we*P.Lq*iq; vq = P.Rs*iq + we*(P.Ld*idg + P.psi);
    ok = (mag <= P.Imax) & (hypot(vd, vq) <= vlim);
    if any(ok)
        k = find(ok); [~, j] = min(mag(ok)); k = k(j);
        idr = idg(k); iqr = sgn*iq(k); Teff = sgn*T; return
    end
    T = 0.97*T;
end
idr = 0; iqr = 0; Teff = 0;
end
