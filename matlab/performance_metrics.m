function m = performance_metrics(out, ts)
%PERFORMANCE_METRICS Section IV-B: t90 and overshoot of torque filtered over 1 ms
%   (centred moving average) relative to the mean steady torque after the step; peak of
%   |i| averaged over one PWM period; steady torque error relative to the demand.
t = out.t; Te = out.Te; dt = t(2) - t(1);
n = round(1e-3/dt); y = conv(Te, ones(1, n)/n, 'same');
pre = t > 0.08 & t < 0.099; late = t > 0.17 & t < 0.199; post = t > ts & t < 0.199;
T0 = mean(Te(pre)); T1 = mean(Te(late)); sg = sign(T1 - T0); if sg == 0, sg = 1; end
k = find(post & sg*y >= sg*(T0 + 0.9*(T1 - T0)), 1);
if isempty(k), m.t90 = NaN; else, m.t90 = (t(k) - ts)*1e3; end
m.over = max(0, max(sg*(y(post) - T1)));
imag = hypot(out.id, out.iq); np = 2*out.nrec;
iavg = conv(imag, ones(1, np)/np, 'same');
m.ipk = max(imag(post)); m.ipk_avg = max(iavg(post));
m.Tss = T1; m.Tstd = std(Te(late)); m.Terr = abs(T1 - out.T_dem)/abs(out.T_dem)*100;
m.fsw = out.fsw/1e3;
end
