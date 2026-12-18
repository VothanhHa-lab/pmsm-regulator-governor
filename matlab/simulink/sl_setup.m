function SL = sl_setup(name, f_khz, n_rpm, Ta, Tb, seed, case_name)
%SL_SETUP Parameter struct SL for the Simulink model pmsm_governor_v8 (torque step at
%   constant speed, Section IV-B), v8 reference model: one-update computation delay,
%   physical dead-time error Vdc*td/T_pwm.
%   Example: SL = sl_setup('Proposed', 3, 8000, 88, 220, 231); assignin('base', 'SL', SL);
%   name: 'DCVR' | 'Proposed' | 'One-step' | 'Tightened' | 'Conditioning AW' |
%         'd-priority AW' | 'Ramp 120 kA/s' | 'Ramp 400 kA/s' | 'Scheduled ramp'
%   (constrained MPC and O-inf governor are only in the Python code)
if nargin < 6 || isempty(seed), seed = 231; end
if nargin < 7, case_name = 'Nominal'; end
here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));                     % init_parameters, dq_ref, model_matrices
P = init_parameters();
Ts = 1/(2*f_khz*1e3);
SL.Ts = Ts; SL.dur = 0.2; SL.ts = 0.1;
SL.nrec = max(4, round(Ts/12.5e-6));               % log samples per update (as Python)
SL.h = Ts/(SL.nrec*64);                            % step of the fixed-step option (ode4); a step 8x coarser changed the governed overshoot by 1.4 N m (Octave check)
SL.solver = 'variable';                            % 'variable' (ode45 + zero crossing) or 'fixed'
% plant (cases of Table 6; controllers keep nominal values)
pl = [P.Rs P.Ld P.Lq P.psi P.p]; Vdc = P.Vdc;
switch case_name
    case 'Nominal'
    case 'Rs+50%',  pl(1) = 1.5*P.Rs;
    case 'L+20%',   pl(2:3) = 1.2*pl(2:3);
    case 'L-20%',   pl(2:3) = 0.8*pl(2:3);
    case 'L-30%',   pl(2:3) = 0.7*pl(2:3);
    case 'Lq-20%',  pl(3) = 0.8*P.Lq;
    case 'psi-10%', pl(4) = 0.9*P.psi;
    case 'psi-15%', pl(4) = 0.85*P.psi;
    case 'psi+5%',  pl(4) = 1.05*P.psi;
    case 'Hot',     pl(4) = 0.9*P.psi; pl(1) = 1.4*P.Rs;
    case 'Vdc-15%', Vdc = 0.85*P.Vdc;
    otherwise, error('case %s not in the Simulink model (saturation cases: Python only)', case_name);
end
SL.pl = pl; SL.Vdc = Vdc;
SL.dvt = Vdc*P.td/(2*Ts);                          % physical dead-time error, T_pwm = 2 Ts
w = n_rpm*2*pi/60; we = P.p*w;
SL.w = w; SL.we = we; SL.th0 = 0;
[ida, iqa] = dq_ref(P, Ta, w, Vdc);
[idb, iqb] = dq_ref(P, Tb, w, Vdc);
SL.idq_a = [ida; iqa]; SL.idq_b = [idb; iqb]; SL.i0 = SL.idq_a;
SL.T_dem = 1.5*P.p*(P.psi*iqb + (P.Ld - P.Lq)*idb*iqb);
% controller model (nominal), warm start at the steady state of the initial demand
[A, B, Bi] = model_matrices(P, we, Ts);
SL.A = A; SL.B = B; SL.Bi = Bi;
SL.v0 = Bi*((eye(2) - A)*SL.i0) + [0; we*P.psi];
SL.e0 = [0; 0]; SL.vmag0 = norm(SL.v0); SL.did0 = 0;
SL.d0 = sl_duty(SL.v0, SL.th0 + 0.5*we*Ts, Vdc); % duties of the first update period
SL.refgen = [P.kv Ts P.v_thr P.Imax];
SL.mtpa = [P.Rs P.Ld P.Lq P.psi P.p P.Imax P.Ppeak P.v_thr];   % controller (nominal) model
SL.mc = [P.Rs P.Ld P.Lq]; SL.p_ctrl = P.p;                    % controller model and pole pairs
SL.Ta = Ta; SL.Tb = Tb;
modes = {'DCVR',0,0; 'Proposed',2,0; 'One-step',1,0; 'Tightened',3,0; 'Conditioning AW',0,1;
         'd-priority AW',0,2; 'Ramp 120 kA/s',4,0; 'Ramp 400 kA/s',4,0; 'Scheduled ramp',5,0};
k = find(strcmp(modes(:, 1), name));
if isempty(k), error('controller %s not in the Simulink model', name); end
slew = 0;
if strcmp(name, 'Ramp 120 kA/s'), slew = 120e3; end
if strcmp(name, 'Ramp 400 kA/s'), slew = 400e3; end
SL.gp = [modes{k, 2} P.kz P.N P.vg P.ig*P.Imax P.tV P.tI slew Ts];
SL.sp = [P.kz P.ovm modes{k, 3}];
SL.sched_rpm = P.sched_rpm; SL.sched_logS = log(P.sched_S);
% measurement noise per update: Python sequence if exported, else MATLAB randn
N = round(SL.dur/Ts);
f = fullfile(here, 'noise', sprintf('noise_f%d_s%d.csv', f_khz, seed));
if exist(f, 'file')
    z = csvread(f, 1, 0); SL.noise_src = 1;
else
    rng(seed, 'twister'); z = [P.sigma_i*randn(N, 2), P.sigma_w*randn(N, 1)]; SL.noise_src = 0;
end
SL.noise = [(0:N-1).'*Ts, z(1:N, :)];
SL.seed = seed;
end
