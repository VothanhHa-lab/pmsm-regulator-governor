function out = run_simulation(name, f_khz, n_rpm, Ta, Tb, seed, cfg, case_name)
%RUN_SIMULATION Torque step at constant speed (Section IV-B), double-update controllers.
%   name: 'DCVR' | 'Proposed' | 'One-step' | 'Tightened' | 'Conditioning AW' |
%         'd-priority AW' | 'Ramp 120 kA/s' | 'Ramp 400 kA/s' | 'Scheduled ramp'
%   cfg: struct with delay (1 or 2) and deadtime_ref ('pwm' or 'update').
%   Example: out = run_simulation('Proposed', 3, 8000, 88, 220, 231);
P = init_parameters();
if nargin < 7 || isempty(cfg), cfg = P.cfg; end
if nargin < 8, case_name = 'Nominal'; end
modes = {'DCVR','none'; 'Proposed','rgN'; 'One-step','rg1'; 'Tightened','tight';
         'Conditioning AW','hanus'; 'd-priority AW','dprio'; 'Ramp 120 kA/s','ramp';
         'Ramp 400 kA/s','ramp'; 'Scheduled ramp','sched'};
mode = modes{strcmp(modes(:,1), name), 2};
Ts = 1/(2*f_khz*1e3); dur = 0.2; ts = 0.1;
nrec = max(4, round(Ts/12.5e-6));
% plant (cases of Table 6; the controllers keep nominal values)
pl = struct('Rs', P.Rs, 'Ld', P.Ld, 'Lq', P.Lq, 'psi', P.psi, 'Vdc', P.Vdc, 'Isat', 0);
switch case_name
    case 'Rs+50%',  pl.Rs = 1.5*P.Rs;
    case 'L+20%',   pl.Ld = 1.2*P.Ld; pl.Lq = 1.2*P.Lq;
    case 'L-20%',   pl.Ld = 0.8*P.Ld; pl.Lq = 0.8*P.Lq;
    case 'L-30%',   pl.Ld = 0.7*P.Ld; pl.Lq = 0.7*P.Lq;
    case 'Lq-20%',  pl.Lq = 0.8*P.Lq;
    case 'psi-10%', pl.psi = 0.9*P.psi;
    case 'psi-15%', pl.psi = 0.85*P.psi;
    case 'psi+5%',  pl.psi = 1.05*P.psi;
    case 'Hot',     pl.psi = 0.9*P.psi; pl.Rs = 1.4*P.Rs;
    case 'Vdc-15%', pl.Vdc = 0.85*P.Vdc;
    case 'Sat3000', pl.Isat = 3000;
    case 'Sat1500', pl.Isat = 1500;
    case 'Sat800',  pl.Isat = 800;
end
w = n_rpm*2*pi/60; we = P.p*w;
[ida, iqa] = dq_ref(P, Ta, w, pl.Vdc);
[idb, iqb] = dq_ref(P, Tb, w, pl.Vdc);
pl.id = ida; pl.iq = iqa; pl.w = w; pl.th = 0;
% controller state (warm start at the steady state of the initial demand)
[A, B, Bi] = model_matrices(P, we, Ts);
st.Ts = Ts; st.vprev = Bi*((eye(2) - A)*[ida; iqa]) + [0; we*P.psi];
st.vmag_u = norm(st.vprev); st.e1 = [0; 0]; st.r = [ida; iqa]; st.r1 = st.r; st.i1 = st.r;
st.did = 0; st.alpha = 1; st.hold = 0; st.scaled = 0; st.slew = 0;
if strcmp(name, 'Ramp 120 kA/s'), st.slew = 120e3; end
if strcmp(name, 'Ramp 400 kA/s'), st.slew = 400e3; end
if strcmp(cfg.deadtime_ref, 'pwm'), t_dt = 2*Ts; else, t_dt = Ts; end
rng(seed, 'twister');
N = round(dur/Ts); ph = 0;
q = repmat(st.vprev, 1, cfg.delay);
[on, off, ph] = modulator(st.vprev, pl.th + 0.5*we*Ts, pl.Vdc, Ts, ph);
REC = zeros(3, N*nrec); AL = zeros(1, N); VU = zeros(1, N); nedges = 0;
for k = 1:N
    t = (k-1)*Ts;
    i = [pl.id; pl.iq] + P.sigma_i*randn(2, 1);
    wm = pl.w + P.sigma_w*randn;
    if t >= ts, idem = [idb; iqb]; else, idem = [ida; iqa]; end
    [v, st] = baseline_controller(st, P, i, wm, pl.Vdc, idem, mode);
    q = [q(:, 2:end), v];
    [on2, off2, ph, ne] = modulator(q(:, 1), pl.th + 1.5*P.p*wm*Ts, pl.Vdc, Ts, ph);
    nedges = nedges + ne;
    [pl, rec] = plant_advance(pl, P, on, off, Ts, nrec, t_dt);
    REC(:, (k-1)*nrec + (1:nrec)) = rec;
    on = on2; off = off2; AL(k) = st.alpha; VU(k) = st.vmag_u;
end
out.t = (1:N*nrec)*Ts/nrec; out.id = REC(1,:); out.iq = REC(2,:); out.Te = REC(3,:);
out.t_ctrl = (0:N-1)*Ts; out.alpha = AL; out.vmag = VU;
out.nrec = nrec; out.Ts = Ts; out.fsw = nedges/(2*3*dur);
out.T_dem = 1.5*P.p*(P.psi*iqb + (P.Ld - P.Lq)*idb*iqb);
out.metrics = performance_metrics(out, ts);
end
