function [on, off, ph, nedge] = modulator(v, th, Vdc, Ts, ph)
%MODULATOR Double-update carrier PWM with min-max zero sequence. The odd half period
%   switches on at (1-d)Ts, the even half switches off at d Ts.
va = cos(th)*v(1) - sin(th)*v(2); vb = sin(th)*v(1) + cos(th)*v(2);
u = [va, -0.5*va + sqrt(3)/2*vb, -0.5*va - sqrt(3)/2*vb];
v0 = -0.5*(max(u) + min(u));
d = min(1, max(0, 0.5 + (u + v0)/Vdc));
ph = 1 - ph; nedge = sum(d > 0 & d < 1);
if ph == 1
    on = (1 - d)*Ts; off = 2*Ts*ones(1, 3);
else
    on = zeros(1, 3); off = d*Ts;
end
end
