function [m, out] = sl_blockcheck(name, f_khz, n_rpm, Ta, Tb, seed, sub)
%SL_BLOCKCHECK Octave/MATLAB emulation of the Simulink diagram built by build_pmsm_simulink.m,
%   WITHOUT Simulink: the same block functions, called in the same order and with the same
%   signals as in Fig. 2 of the paper, the same unit delays, the triangular carrier compared
%   with the delayed duties, and a fixed-step RK4 for the continuous PMSM (ode4 option).
%   Block order per update k (t = k Ts):
%     Sensors (Clarke, Park, encoder, noise) -> T* -> MTPA/FW search -> Voltage loop (7)
%     -> model (6) -> Reference governor -> Discrete regulator (8) -> Voltage scaling
%     -> Inverse Park -> SVPWM duties -> computation delay z^-1 -> carrier compare -> Inverter (abc, dead time) -> PMSM.
%   sub: solver steps per log sample (default 16; SL.h corresponds to 64).
if nargin < 7, sub = 16; end
here = fileparts(mfilename('fullpath')); addpath(here); addpath(fullfile(here, '..'));
SL = sl_setup(name, f_khz, n_rpm, Ta, Tb, seed);
Ts = SL.Ts; nrec = SL.nrec; h = Ts/(nrec*sub); N = round(SL.dur/Ts);
idq = SL.i0; th = SL.th0;                                   % PMSM integrator states
z_did = SL.did0; z_vmag = SL.vmag0; z_r = SL.i0; z_i = SL.i0; z_e = SL.e0; z_v = SL.v0;
z_d = SL.d0;                                                % computation delay (PWM block)
Te_log = zeros(1, N*nrec); id_log = Te_log; iq_log = Te_log; AL = zeros(1, N); c = 0;
for k = 0:N-1
    t = k*Ts;
    % ---- PMSM outputs and Sensors, abc-dq (ZOH at t = k Ts)
    iabc = sl_dq2abc(idq, th);                              % current sensors
    i_meas = sl_park(sl_clarke(iabc), th) + SL.noise(k+1, 2:3).';   % Clarke, Park (encoder angle)
    wm_meas = SL.w + SL.noise(k+1, 4); th_meas = th; Vdc_meas = SL.Vdc; wm_ref = SL.w;
    iabc_s = iabc;                                          % Inverter: i_abc at update instant
    % ---- control blocks
    if t >= SL.ts, T = SL.Tb; else, T = SL.Ta; end          % T* (Step block)
    idem = sl_mtpa(T, wm_ref, Vdc_meas, SL.mtpa);           % MTPA - field-weakening search
    [istar, did] = sl_refgen(idem, z_did, z_vmag, Vdc_meas, SL.refgen);   % Voltage loop (7)
    [A, B, Bi] = sl_model(SL.p_ctrl*wm_meas, Ts, SL.mc);    % Regulator model (6)
    [r, al] = sl_governor(i_meas, istar, z_r, z_i, z_e, z_v, wm_meas, Vdc_meas, A, Bi, ...
                          SL.gp, SL.sched_rpm, SL.sched_logS);            % Reference governor
    [u, e] = sl_regulator(r, i_meas, z_e, z_v, A, Bi, SL.sp(1));          % Discrete regulator (8)
    [v, e_st, vmag_u] = sl_scaling(u, e, z_e, z_v, A, B, Vdc_meas, SL.sp); % Voltage scaling
    vab = sl_ipark(v, th_meas + 1.5*SL.p_ctrl*wm_meas*Ts);                % Inverse Park
    d = sl_svpwm(vab, Vdc_meas);                                          % SVPWM duties
    d_now = z_d;                                            % output of the computation delay
    % ---- unit delays update
    z_did = did; z_vmag = vmag_u; z_r = r; z_i = i_meas; z_e = e_st; z_v = v; z_d = d;
    AL(k+1) = al;
    % ---- continuous part over [k Ts, (k+1) Ts)
    falling = mod(k, 2) == 0;                               % carrier 1 -> 0 -> 1, period 2 Ts
    for j = 1:nrec*sub
        tl = (j-1)*h;
        [idq, th] = rk4(idq, th, tl, h, d_now, iabc_s, Ts, SL, falling);
        if mod(j, sub) == 0
            c = c + 1; [~, Te] = sl_motor([0; 0], idq, SL.we, SL.pl);
            Te_log(c) = Te; id_log(c) = idq(1); iq_log(c) = idq(2);
        end
    end
end
out.t = (1:c)*Ts/nrec; out.Te = Te_log; out.id = id_log; out.iq = iq_log; out.alpha = AL;
out.nrec = nrec; out.Ts = Ts; out.fsw = NaN; out.T_dem = SL.T_dem;
m = performance_metrics(out, SL.ts);
fprintf('%-16s %5d r/min seed %d sub %d (block emulation): over %.2f N m, t90 %.3f ms, ipk_avg %.1f A, Terr %.2f %%\n', ...
    name, n_rpm, seed, sub, m.over, m.t90, m.ipk_avg, m.Terr);
end

function [x, th] = rk4(x, th, tl, h, d, iabc_s, Ts, SL, falling)
f = @(tt, xx, tht) deriv(tt, xx, tht, d, iabc_s, Ts, SL, falling);
[k1, w1] = f(tl, x, th);
[k2, w2] = f(tl + h/2, x + h/2*k1, th + h/2*w1);
[k3, w3] = f(tl + h/2, x + h/2*k2, th + h/2*w2);
[k4, w4] = f(tl + h, x + h*k3, th + h*w3);
x = x + h/6*(k1 + 2*k2 + 2*k3 + k4); th = th + h/6*(w1 + 2*w2 + 2*w3 + w4);
end

function [dx, dth] = deriv(tl, x, th, d, iabc_s, Ts, SL, falling)
if falling, cr = 1 - tl/Ts; else, cr = tl/Ts; end
S = double(d > cr);                                         % d > carrier
vabc = sl_inverter(S, iabc_s, SL.Vdc, SL.dvt);              % Inverter
vdq = sl_abc2dq(vabc, th);                                  % PMSM: abc to dq
[dx, ~] = sl_motor(vdq, x, SL.we, SL.pl); dth = SL.pl(5)*SL.w;
end
