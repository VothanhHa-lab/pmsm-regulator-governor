function d = sl_svpwm(vab, Vdc)
%SL_SVPWM Space-vector PWM as carrier-based modulation with min-max zero-sequence injection:
%   alpha-beta voltage command -> phase duties d_abc in [0, 1].
%#codegen
u = [vab(1); -0.5*vab(1) + sqrt(3)/2*vab(2); -0.5*vab(1) - sqrt(3)/2*vab(2)];
v0 = -0.5*(max(u) + min(u));
d = min(1, max(0, 0.5 + (u + v0)/Vdc));
end
