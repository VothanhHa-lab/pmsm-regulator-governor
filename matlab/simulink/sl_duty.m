function d = sl_duty(v, th, Vdc)
%SL_DUTY Carrier-based modulation with min-max zero-sequence injection: phase duties.
%#codegen
c = cos(th); s = sin(th);
va = c*v(1) - s*v(2); vb = s*v(1) + c*v(2);
u = [va; -0.5*va + sqrt(3)/2*vb; -0.5*va - sqrt(3)/2*vb];
v0 = -0.5*(max(u) + min(u));
d = min(1, max(0, 0.5 + (u + v0)/Vdc));
end
