function [u, e] = sl_regulator(r, i, e_prev, v_prev, A, Bi, kz)
%SL_REGULATOR Discrete regulator (8), unscaled output: u(k) = v(k-1) + kz B^-1 [e(k) - A e(k-1)].
%#codegen
e = r - i;
u = v_prev + kz*Bi*(e - A*e_prev);
end
