function vabc = sl_inverter(S, iabc_s, Vdc, dvt)
%SL_INVERTER Two-level inverter: switch states S (3x1, 0/1) to phase voltages (to the star
%   point). Dead time as an average phase-voltage error -sign(i_x) Vdc td/T_pwm (dvt), with the
%   phase currents taken at the start of the update (iabc_s), as in the Python plant.
%#codegen
dv = -dvt*sgn(iabc_s);
ua = Vdc*(2*S(1) - S(2) - S(3))/3 + dv(1);
ub = Vdc*(2*S(2) - S(1) - S(3))/3 + dv(2);
uc = Vdc*(2*S(3) - S(1) - S(2))/3 + dv(3);
m = (ua + ub + uc)/3;
vabc = [ua - m; ub - m; uc - m];
end

function y = sgn(x)
% sign with sgn(0) = +1, as Python math.copysign
y = ones(size(x)); y(x < 0) = -1;
end
