function [istar, did] = sl_refgen(idem, did_prev, vmag_prev, Vdc, rp)
%SL_REFGEN Voltage loop (7) and current-circle clamp of the demand (one update).
%   rp = [kv Ts vthr Imax]; Vb = Vdc/sqrt(3) from the measured DC voltage.
%#codegen
kv = rp(1); Ts = rp(2); vthr = rp(3); Imax = rp(4); Vb = Vdc/sqrt(3);
did = min(0, did_prev + kv*Ts*(vthr*Vb - vmag_prev));
idr = max(-Imax, idem(1) + did);
iqm = sqrt(max(Imax^2 - idr^2, 0));
istar = [idr; max(-iqm, min(iqm, idem(2)))];
end
