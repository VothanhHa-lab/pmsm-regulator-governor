function [v, e_st, vmag_u] = sl_scaling(u, e, e_prev, v_prev, A, B, Vdc, sp)
%SL_SCALING Voltage scaling of the regulator output to vmax = 1.1 Vb (Section III-C).
%   sp = [kz ovm aw]; aw 0: magnitude scaling (DCVR), 1: conditioning anti-windup (stored error
%   replaced by the realizable error), 2: d-axis priority. Outputs v(k), the error stored for the
%   next update and the unscaled magnitude ||v^u(k)|| used by the voltage loop (7).
%#codegen
kz = sp(1); vmax = sp(2)*Vdc/sqrt(3); aw = sp(3);
vmag_u = norm(u); v = u; e_st = e;
if vmag_u > vmax
    if aw == 2
        v(1) = max(-vmax, min(vmax, u(1)));
        v(2) = sign(u(2))*sqrt(max(vmax^2 - v(1)^2, 0));
    else
        v = u*vmax/vmag_u;
    end
    if aw == 1
        e_st = A*e_prev + B*(v - v_prev)/kz;
    end
end
end
