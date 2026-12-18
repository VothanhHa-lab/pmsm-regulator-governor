function [Te, id, iq, alpha] = drive_update_step(t, name, f_khz, n_rpm)
%DRIVE_UPDATE_STEP One controller update and one plant period for the Simulink model.
%   Called extrinsically by the MATLAB Function block of build_simulink_model.m.
persistent S
P = init_parameters();
if isempty(S) || t == 0
    S = init_state(P, name, f_khz, n_rpm);
end
Ts = S.st.Ts; w = S.pl.w;
i = [S.pl.id; S.pl.iq] + P.sigma_i*randn(2, 1); wm = w + P.sigma_w*randn;
if t >= 0.1, idem = S.ib; else, idem = S.ia; end
[v, S.st] = baseline_controller(S.st, P, i, wm, S.pl.Vdc, idem, S.mode);
S.q = [S.q(:, 2:end), v];
[on2, off2, S.ph] = modulator(S.q(:, 1), S.pl.th + 1.5*P.p*wm*Ts, S.pl.Vdc, Ts, S.ph);
[S.pl, rec] = plant_advance(S.pl, P, S.on, S.off, Ts, 1, S.t_dt);
S.on = on2; S.off = off2;
Te = rec(3, end); id = rec(1, end); iq = rec(2, end); alpha = S.st.alpha;
end

function S = init_state(P, name, f_khz, n_rpm)
modes = {'DCVR','none'; 'Proposed','rgN'; 'One-step','rg1'; 'Tightened','tight';
         'Conditioning AW','hanus'; 'd-priority AW','dprio'; 'Scheduled ramp','sched'};
S.mode = modes{strcmp(modes(:,1), name), 2};
Ts = 1/(2*f_khz*1e3); w = n_rpm*2*pi/60; we = P.p*w;
[ida, iqa] = dq_ref(P, 88, w); [idb, iqb] = dq_ref(P, 220, w);
S.ia = [ida; iqa]; S.ib = [idb; iqb];
S.pl = struct('Rs', P.Rs, 'Ld', P.Ld, 'Lq', P.Lq, 'psi', P.psi, 'Vdc', P.Vdc, 'Isat', 0, ...
    'id', ida, 'iq', iqa, 'w', w, 'th', 0);
[A, ~, Bi] = model_matrices(P, we, Ts);
st.Ts = Ts; st.vprev = Bi*((eye(2) - A)*S.ia) + [0; we*P.psi]; st.vmag_u = norm(st.vprev);
st.e1 = [0; 0]; st.r = S.ia; st.r1 = S.ia; st.i1 = S.ia; st.did = 0; st.alpha = 1;
st.hold = 0; st.scaled = 0; st.slew = 0; S.st = st;
S.q = repmat(st.vprev, 1, P.cfg.delay); S.ph = 0;
if strcmp(P.cfg.deadtime_ref, 'pwm'), S.t_dt = 2*Ts; else, S.t_dt = Ts; end
[S.on, S.off, S.ph] = modulator(st.vprev, 0.5*we*Ts, P.Vdc, Ts, S.ph);
rng(231, 'twister');
end
