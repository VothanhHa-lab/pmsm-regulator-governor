function [pl, rec] = plant_advance(pl, P, on, off, Ts, nrec, t_dt)
%PLANT_ADVANCE One update period of the switching-inverter IPMSM (Section II-A).
%   RK4 between switching edges and logging points; dead time as average phase-voltage
%   error Vdc*td/t_dt; optional saturation model (5) when pl.Isat > 0.
%   pl: struct with fields id, iq, w (mech. rad/s, held constant), th, Vdc, Isat.
grid = Ts*(1:nrec)/nrec;
ed = [on(on > 0 & on < Ts), off(off > 0 & off < Ts)];
tt = unique([grid, ed]);
ia = cos(pl.th)*pl.id - sin(pl.th)*pl.iq; ib = sin(pl.th)*pl.id + cos(pl.th)*pl.iq;
ic = [ia, -0.5*ia + sqrt(3)/2*ib, -0.5*ia - sqrt(3)/2*ib];
dv = -sign(ic)*pl.Vdc*P.td/t_dt;
x = [pl.id; pl.iq; pl.th]; t0 = 0; g = 1; rec = zeros(3, nrec);
for t1 = tt
    mid = 0.5*(t0 + t1);
    S = double(on <= mid & mid < off);
    u = pl.Vdc*[2*S(1)-S(2)-S(3), 2*S(2)-S(1)-S(3), 2*S(3)-S(1)-S(2)]/3 + dv;
    va = (2*u(1) - u(2) - u(3))/3; vb = (u(2) - u(3))/sqrt(3);
    h = t1 - t0;
    k1 = f(x, va, vb, pl, P); k2 = f(x + 0.5*h*k1, va, vb, pl, P);
    k3 = f(x + 0.5*h*k2, va, vb, pl, P); k4 = f(x + h*k3, va, vb, pl, P);
    x = x + h/6*(k1 + 2*k2 + 2*k3 + k4); t0 = t1;
    if g <= nrec && t1 >= grid(g) - 1e-12
        rec(:, g) = [x(1); x(2); torque(x(1), x(2), pl, P)]; g = g + 1;
    end
end
pl.id = x(1); pl.iq = x(2); pl.th = x(3);
end

function dx = f(x, va, vb, pl, P)
id = x(1); iq = x(2); th = x(3); we = P.p*pl.w;
vd = cos(th)*va + sin(th)*vb; vq = -sin(th)*va + cos(th)*vb;
if pl.Isat > 0
    k = 1/pl.Isat^2; s = 1/sqrt(1 + (id^2 + iq^2)*k);
    sd = -k*s^3*id; sq = -k*s^3*iq;
    ld = P.psi + pl.Ld*s*id; lq = pl.Lq*s*iq;
    L = [pl.Ld*(s + id*sd), pl.Ld*id*sq; pl.Lq*iq*sd, pl.Lq*(s + iq*sq)];
    di = L\[vd - pl.Rs*id + we*lq; vq - pl.Rs*iq - we*ld];
else
    di = [(vd - pl.Rs*id + we*pl.Lq*iq)/pl.Ld; (vq - pl.Rs*iq - we*pl.Ld*id - we*pl.psi)/pl.Lq];
end
dx = [di; we];
end

function T = torque(id, iq, pl, P)
s = 1; if pl.Isat > 0, s = 1/sqrt(1 + (id^2 + iq^2)/pl.Isat^2); end
T = 1.5*P.p*(pl.psi*iq + (pl.Ld - pl.Lq)*s*id*iq);
end
