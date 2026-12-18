function P = init_parameters()
%INIT_PARAMETERS Drive parameters (Table 2) and controller values (Table 3), IEEE Access v7.
%   Mirrors code/params.py of the Python rebuild. Values marked ASSUMED-REBUILD are not in
%   the manuscript.
P.Rs   = 0.0101;     % ohm   assumed, 5 % copper loss
P.Ld   = 80e-6;      % H     derived
P.Lq   = 160e-6;     % H     derived
P.psi  = 0.1078;     % Wb    derived
P.p    = 3;          % -     pole pairs (assumed)
P.Vdc  = 345;        % V     published
P.Imax = 800;        % A     assumed
P.Tpeak = 440;       % N m   published
P.Ppeak = 194e3;     % W     published
P.sigma_i = 0.5;     % A     current-sensor noise (std)
P.sigma_w = 0.2;     % rad/s speed noise, ASSUMED-REBUILD
P.td   = 2e-6;       % s     dead time
% Table 3
P.kz = 0.25; P.kv = 600; P.v_thr = 0.95; P.ovm = 1.10;
P.vg = 1.0;  P.ig = 1.05; P.N = 11; P.tV = 0.91; P.tI = 4.53;   % measured back-off (v7: 8.2 V, 24 A)
P.sched_rpm = [1500 4000 6000 8000 10000];
P.sched_S   = [800e3 800e3 140e3 140e3 200e3];   % A/s, v8 retune on seeds 1-3 (v7: 400 140 100 120 400 kA/s)
% Timing configuration (see README): 'replica' reproduces the manuscript's numbers,
% 'corrected' follows the manuscript's text (one-update delay, physical dead time).
% Reference model v8 (user decision 2026-12-17): one-update delay, physical dead time.
P.cfg.delay = 1; P.cfg.deadtime_ref = 'pwm';
end
