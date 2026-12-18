function [v, e, vmag_u] = sl_dcvr(r, i, e_prev, v_prev, A, B, Bi, Vdc, kz, sp)
%SL_DCVR Discrete regulator (8) followed by voltage scaling (used by sl_blockcheck only).
%#codegen
[u, e0] = sl_regulator(r, i, e_prev, v_prev, A, Bi, kz);
[v, e, vmag_u] = sl_scaling(u, e0, e_prev, v_prev, A, B, Vdc, sp);
end
