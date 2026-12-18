function [idq, Teff] = sl_mtpa(T, wm, Vdc, mp)
%SL_MTPA MTPA / field-weakening search of Section III-B (same rule as dq_ref.m and the Python
%   reference generator): smallest |i| meeting torque (4), |i| <= Imax, the steady voltage
%   bound 0.95 Vdc/sqrt(3) from the measured DC voltage and the peak power limit; if no
%   current pair meets T, T is reduced in steps of 3 %.  mp = [Rs Ld Lq psi p Imax Ppeak vthr]
%#codegen
Rs = mp(1); Ld = mp(2); Lq = mp(3); psi = mp(4); p = mp(5); Imax = mp(6); Ppk = mp(7); vthr = mp(8);
sg = 1; if T < 0, sg = -1; end
T = abs(T);
if abs(wm) > 1, T = min(T, Ppk/abs(wm)); end
we = p*abs(wm); vlim = vthr*Vdc/sqrt(3);
idg = linspace(-Imax, 0, 241);
den = 1.5*p*(psi + (Ld - Lq)*idg);
idq = [0; 0]; Teff = 0;
for it = 1:200
    iq = T./den; mag = sqrt(idg.^2 + iq.^2);
    vd = Rs*idg - we*Lq*iq; vq = Rs*iq + we*(Ld*idg + psi);
    best = inf; kb = 0;
    for k = 1:241
        if mag(k) <= Imax && sqrt(vd(k)^2 + vq(k)^2) <= vlim && mag(k) < best
            best = mag(k); kb = k;
        end
    end
    if kb > 0
        idq = [idg(kb); sg*iq(kb)]; Teff = sg*T; return
    end
    T = 0.97*T;
end
end
