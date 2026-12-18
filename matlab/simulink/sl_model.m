function [A, B, Bi] = sl_model(we, Ts, mc)
%SL_MODEL Regulator model (6) at the measured electrical speed: i(k+1) = A i(k) + B [v + w],
%   A = exp(F Ts), B = F^-1 (A - I) G, with the speed rounded to 5 rad/s as in the Python
%   model cache.  mc = [Rs Ld Lq] of the controller (nominal) model.
%#codegen
we = 5*round(we/5);
Rs = mc(1); Ld = mc(2); Lq = mc(3);
F = [-Rs/Ld, we*Lq/Ld; -we*Ld/Lq, -Rs/Lq];
G = [1/Ld, 0; 0, 1/Lq];
A = expm(F*Ts); B = F\((A - eye(2))*G); Bi = inv(B);
end
