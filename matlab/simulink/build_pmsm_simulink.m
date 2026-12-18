function mdl = build_pmsm_simulink(mdl)
%BUILD_PMSM_SIMULINK Generate the Simulink model of the governed drive in the standard FOC
%   layout, with the blocks and equations of the paper (Fig. 2):
%
%   T* -> MTPA / field-weakening search (id*, iq*) -> Voltage loop (7) -> Reference governor
%      -> dq current regulator: Discrete regulator (8) + Voltage scaling -> v_dq*
%      -> Inverse Park dq->alpha-beta (theta_e + 1.5 w_e Ts) -> SVPWM, double update
%         (computation delay z^-1 of Assumption 1, carrier compare) -> Inverter -> PMSM
%   feedback: current sensors i_abc -> Clarke abc->alpha-beta -> Park alpha-beta->dq (theta_e
%   from the encoder) -> i_dq to the governor and the regulator; encoder omega_m to the
%   regulator model A(we), B(we) (6), the MTPA block and the inverse Park; V_dc measured;
%   ||v^u|| from the voltage scaling back to the voltage loop; v(k-1), e(k-1), r(k-1), i(k-1)
%   (unit delays) into the governor.
%
%   All parameters come from the struct SL in the base workspace (see sl_setup.m).
%   Usage:  SL = sl_setup('Proposed', 3, 8000, 88, 220, 231); assignin('base','SL',SL);
%           build_pmsm_simulink;  out = sim('pmsm_governor_v8');
%   Solver: variable-step ode45 with zero-crossing detection (default) or fixed-step ode4
%   (SL.solver = 'fixed').  NOT YET RUN IN SIMULINK: checked against an Octave emulation only.
if nargin < 1, mdl = 'pmsm_governor_v8'; end
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
set_param(mdl, 'StopTime', 'SL.dur', 'ReturnWorkspaceOutputs', 'on', 'SaveTime', 'off', ...
    'SaveOutput', 'off', 'SignalLogging', 'off', 'SaveFormat', 'Array');
sl_set_solver(mdl, evalin('base', 'SL'));
L = @(lib) ['simulink/' lib];
y0 = 100;                                   % main signal row, as in Fig. 2

%% ======================= control blocks (top row of Fig. 2) =======================
add_block(L('Sources/Step'), [mdl '/T* (torque demand)'], 'Position', [20 y0 80 y0+40], ...
    'Time', 'SL.ts', 'Before', 'SL.Ta', 'After', 'SL.Tb', 'SampleTime', 'SL.Ts');
add_mfun([mdl '/MTPA - field-weakening search'], [130 y0-10 280 y0+70], ...
    ['function idq_dem = f(T, wm, Vdc, SL)', newline, ...
     '[idq_dem, ~] = sl_mtpa(T, wm, Vdc, SL.mtpa);']);
add_mfun([mdl '/Voltage loop (7)'], [340 y0-10 480 y0+70], ...
    ['function [istar, did] = f(idem, did_prev, vmag_prev, Vdc, SL)', newline, ...
     '[istar, did] = sl_refgen(idem, did_prev, vmag_prev, Vdc, SL.refgen);']);
add_mfun([mdl '/Reference governor'], [560 y0-30 740 y0+150], ...
    ['function [r, alpha] = f(istar, i, r_prev, i_prev, e_prev, v_prev, wm, Vdc, A, Bi, SL)', newline, ...
     '[r, alpha] = sl_governor(i, istar, r_prev, i_prev, e_prev, v_prev, wm, Vdc, A, Bi, SL.gp, SL.sched_rpm, SL.sched_logS);']);
add_mfun([mdl '/Discrete regulator (8)'], [820 y0-10 970 y0+110], ...
    ['function [u, e] = f(r, i, e_prev, v_prev, A, Bi, SL)', newline, ...
     '[u, e] = sl_regulator(r, i, e_prev, v_prev, A, Bi, SL.sp(1));']);
add_mfun([mdl '/Voltage scaling'], [1040 y0-10 1180 y0+130], ...
    ['function [v, e_st, vmag_u] = f(u, e, e_prev, v_prev, A, B, Vdc, SL)', newline, ...
     '[v, e_st, vmag_u] = sl_scaling(u, e, e_prev, v_prev, A, B, Vdc, SL.sp);']);
add_mfun([mdl '/Regulator model A(we), B(we) (6)'], [820 y0+220 970 y0+290], ...
    ['function [A, B, Bi] = f(wm, SL)', newline, ...
     '[A, B, Bi] = sl_model(SL.p_ctrl*wm, SL.Ts, SL.mc);']);
% unit delays (stored quantities of the regulator and the governor)
ud = {'z^-1 r', 'SL.i0', [760 y0+330 790 y0+360];   'z^-1 i', 'SL.i0', [500 y0+330 530 y0+360];
      'z^-1 e', 'SL.e0', [1220 y0+170 1250 y0+200];  'z^-1 v', 'SL.v0', [1220 y0+230 1250 y0+260];
      'z^-1 vmag', 'SL.vmag0', [1220 y0-100 1250 y0-70]; 'z^-1 did', 'SL.did0', [400 y0+120 430 y0+150]};
for k = 1:size(ud, 1)
    add_block(L('Discrete/Unit Delay'), [mdl '/' ud{k, 1}], 'Position', ud{k, 3}, ...
        'InitialCondition', ud{k, 2}, 'SampleTime', 'SL.Ts');
end

%% ======================= Inverse Park and SVPWM (with the computation delay) ===========
add_mfun([mdl '/Inverse Park dq-alphabeta'], [1250 y0-10 1370 y0+90], ...
    ['function vab = f(v, th, wm, SL)', newline, ...
     'vab = sl_ipark(v, th + 1.5*SL.p_ctrl*wm*SL.Ts);   % angle advance to the middle of the application period']);
pw = [mdl '/SVPWM, double update'];
add_sub(pw, [1420 y0-10 1540 y0+90]);
in_ports(pw, {'v_alphabeta', 'Vdc'});
add_mfun([pw '/SVPWM duties (min-max zero sequence)'], [140 30 300 130], ...
    ['function d = f(vab, Vdc)', newline, 'd = sl_svpwm(vab, Vdc);']);
add_block(L('Discrete/Unit Delay'), [pw '/Computation delay z^-1 (Assumption 1)'], ...
    'Position', [360 60 420 100], 'InitialCondition', 'SL.d0', 'SampleTime', 'SL.Ts');
add_block(L('Sources/Repeating Sequence'), [pw '/Triangular carrier'], 'Position', [360 160 420 200], ...
    'rep_seq_t', '[0 SL.Ts 2*SL.Ts]', 'rep_seq_y', '[1 0 1]');
add_block(L('Logic and Bit Operations/Relational Operator'), [pw '/d > carrier'], ...
    'Position', [480 70 520 170], 'Operator', '>', 'ZeroCross', 'on');
add_block(L('Signal Attributes/Data Type Conversion'), [pw '/to double'], ...
    'Position', [560 105 610 135], 'OutDataTypeStr', 'double');
add_block(L('Sinks/Out1'), [pw '/S_abc'], 'Position', [660 110 690 130]);
ln(pw, 'v_alphabeta/1', 'SVPWM duties (min-max zero sequence)/1'); ln(pw, 'Vdc/1', 'SVPWM duties (min-max zero sequence)/2');
ln(pw, 'SVPWM duties (min-max zero sequence)/1', 'Computation delay z^-1 (Assumption 1)/1');
ln(pw, 'Computation delay z^-1 (Assumption 1)/1', 'd > carrier/1'); ln(pw, 'Triangular carrier/1', 'd > carrier/2');
ln(pw, 'd > carrier/1', 'to double/1'); ln(pw, 'to double/1', 'S_abc/1');

%% ======================= Inverter (two-level, dead time) ==============================
iv = [mdl '/Inverter'];
add_sub(iv, [1490 y0-10 1610 y0+90]);
in_ports(iv, {'S_abc', 'i_abc', 'Vdc'});
add_block(L('Discrete/Zero-Order Hold'), [iv '/i_abc at update instant'], 'Position', [100 75 140 115], 'SampleTime', 'SL.Ts');
add_mfun([iv '/Switches and dead time'], [200 20 360 160], ...
    ['function vabc = f(S, iabc_s, Vdc, SL)', newline, 'vabc = sl_inverter(S, iabc_s, Vdc, SL.dvt);']);
add_block(L('Sinks/Out1'), [iv '/v_abc'], 'Position', [420 80 450 100]);
ln(iv, 'S_abc/1', 'Switches and dead time/1'); ln(iv, 'i_abc/1', 'i_abc at update instant/1');
ln(iv, 'i_abc at update instant/1', 'Switches and dead time/2'); ln(iv, 'Vdc/1', 'Switches and dead time/3');
ln(iv, 'Switches and dead time/1', 'v_abc/1');

%% ======================= PMSM (2)-(4), constant speed ==================================
pm = [mdl '/PMSM'];
add_sub(pm, [1670 y0-10 1800 y0+110]);
in_ports(pm, {'v_abc'});
add_block(L('Sources/Constant'), [pm '/omega_m (constant speed)'], 'Position', [20 260 100 290], 'Value', 'SL.w');
add_block(L('Math Operations/Gain'), [pm '/p'], 'Position', [140 260 170 290], 'Gain', 'SL.pl(5)');
add_block(L('Continuous/Integrator'), [pm '/Integrator theta_e'], 'Position', [210 255 250 295], 'InitialCondition', 'SL.th0');
add_mfun([pm '/abc to dq'], [140 30 260 110], ['function vdq = f(vabc, th)', newline, 'vdq = sl_abc2dq(vabc, th);']);
add_mfun([pm '/dq model (2)-(4)'], [320 30 460 130], ...
    ['function [didq, Te] = f(vdq, idq, SL)', newline, '[didq, Te] = sl_motor(vdq, idq, SL.we, SL.pl);']);
add_block(L('Continuous/Integrator'), [pm '/Integrator i_dq'], 'Position', [520 40 560 80], 'InitialCondition', 'SL.i0');
add_mfun([pm '/dq to abc'], [620 30 740 110], ['function iabc = f(idq, th)', newline, 'iabc = sl_dq2abc(idq, th);']);
outs = {'i_abc', 'Te', 'theta_e', 'omega_m', 'i_dq'};
for k = 1:5, add_block(L('Sinks/Out1'), [pm '/' outs{k}], 'Position', [820 40+50*(k-1) 850 60+50*(k-1)]); end
ln(pm, 'v_abc/1', 'abc to dq/1'); ln(pm, 'Integrator theta_e/1', 'abc to dq/2');
ln(pm, 'abc to dq/1', 'dq model (2)-(4)/1'); ln(pm, 'Integrator i_dq/1', 'dq model (2)-(4)/2');
ln(pm, 'dq model (2)-(4)/1', 'Integrator i_dq/1');
ln(pm, 'Integrator i_dq/1', 'dq to abc/1'); ln(pm, 'Integrator theta_e/1', 'dq to abc/2');
ln(pm, 'omega_m (constant speed)/1', 'p/1'); ln(pm, 'p/1', 'Integrator theta_e/1');
ln(pm, 'dq to abc/1', 'i_abc/1'); ln(pm, 'dq model (2)-(4)/2', 'Te/1'); ln(pm, 'Integrator theta_e/1', 'theta_e/1');
ln(pm, 'omega_m (constant speed)/1', 'omega_m/1'); ln(pm, 'Integrator i_dq/1', 'i_dq/1');

add_block(L('Sources/Constant'), [mdl '/DC link V_dc'], 'Position', [1490 y0+170 1560 y0+200], 'Value', 'SL.Vdc');

%% ======================= Sensors: current sensors, Clarke, Park, encoder ===============
se = [mdl '/Sensors: Clarke, Park, encoder'];
add_sub(se, [1600 y0+330 1760 y0+470]);
in_ports(se, {'i_abc', 'theta_e', 'omega_m', 'Vdc'});
zs = {'Current sensors i_abc (ZOH)', 'Encoder theta_e (ZOH)', 'Encoder omega_m (ZOH)', 'DC-link sensor (ZOH)'};
for k = 1:4
    add_block(L('Discrete/Zero-Order Hold'), [se '/' zs{k}], 'Position', [100 30+70*(k-1) 140 60+70*(k-1)], 'SampleTime', 'SL.Ts');
    ln(se, sprintf('%s/1', pick({'i_abc', 'theta_e', 'omega_m', 'Vdc'}, k)), [zs{k} '/1']);
end
add_mfun([se '/Clarke abc-alphabeta'], [190 20 290 80], ['function iab = f(iabc)', newline, 'iab = sl_clarke(iabc);']);
add_mfun([se '/Park alphabeta-dq'], [320 20 420 100], ['function idq = f(iab, th)', newline, 'idq = sl_park(iab, th);']);
add_block(L('Sources/From Workspace'), [se '/Sensor noise (Python sequence)'], 'Position', [200 300 300 330], ...
    'VariableName', 'SL.noise', 'SampleTime', 'SL.Ts', 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value');
add_block(L('Signal Routing/Demux'), [se '/noise split'], 'Position', [330 295 335 335], 'Outputs', '[2 1]');
add_block(L('Math Operations/Add'), [se '/i + noise'], 'Position', [460 40 490 100]);
add_block(L('Math Operations/Add'), [se '/omega + noise'], 'Position', [460 170 490 230]);
so = {'i_dq (measured)', 'omega_m (measured)', 'theta_e (measured)', 'Vdc (measured)', 'omega_m for reference generator'};
for k = 1:5, add_block(L('Sinks/Out1'), [se '/' so{k}], 'Position', [560 40+60*(k-1) 590 60+60*(k-1)]); end
ln(se, [zs{1} '/1'], 'Clarke abc-alphabeta/1'); ln(se, 'Clarke abc-alphabeta/1', 'Park alphabeta-dq/1');
ln(se, [zs{2} '/1'], 'Park alphabeta-dq/2');
ln(se, 'Sensor noise (Python sequence)/1', 'noise split/1');
ln(se, 'Park alphabeta-dq/1', 'i + noise/1'); ln(se, 'noise split/1', 'i + noise/2');
ln(se, [zs{3} '/1'], 'omega + noise/1'); ln(se, 'noise split/2', 'omega + noise/2');
ln(se, 'i + noise/1', 'i_dq (measured)/1'); ln(se, 'omega + noise/1', 'omega_m (measured)/1');
ln(se, [zs{2} '/1'], 'theta_e (measured)/1'); ln(se, [zs{4} '/1'], 'Vdc (measured)/1');
ln(se, [zs{3} '/1'], 'omega_m for reference generator/1');

%% ======================= Logging =======================================================
tw = {'Te_log', [1880 y0 1940 y0+30]; 'idq_log', [1880 y0+60 1940 y0+90];
      'alpha_log', [820 y0-110 880 y0-80]; 'vmag_log', [1300 y0-110 1360 y0-80]};
st = {'SL.Ts/SL.nrec', 'SL.Ts/SL.nrec', 'SL.Ts', 'SL.Ts'};
for k = 1:4
    add_block(L('Sinks/To Workspace'), [mdl '/' tw{k, 1}], 'Position', tw{k, 2}, ...
        'VariableName', tw{k, 1}, 'SaveFormat', 'Array', 'SampleTime', st{k}, 'MaxDataPoints', 'inf');
end

%% ======================= Wiring (arrows of Fig. 2) =====================================
G = 'Reference governor'; R = 'Discrete regulator (8)'; V = 'Voltage scaling'; M = 'Regulator model A(we), B(we) (6)';
S = 'Sensors: Clarke, Park, encoder';
% forward path
ln(mdl, 'T* (torque demand)/1', 'MTPA - field-weakening search/1');
ln(mdl, 'MTPA - field-weakening search/1', 'Voltage loop (7)/1');
ln(mdl, 'Voltage loop (7)/1', [G '/1']);
ln(mdl, [G '/1'], [R '/1']);
ln(mdl, [R '/1'], [V '/1']); ln(mdl, [R '/2'], [V '/2']);
ln(mdl, [V '/1'], 'Inverse Park dq-alphabeta/1');
ln(mdl, 'Inverse Park dq-alphabeta/1', 'SVPWM, double update/1');
ln(mdl, 'SVPWM, double update/1', 'Inverter/1');
ln(mdl, 'Inverter/1', 'PMSM/1');
ln(mdl, 'DC link V_dc/1', 'Inverter/3');
% plant to sensors
ln(mdl, 'PMSM/1', 'Inverter/2'); ln(mdl, 'PMSM/1', [S '/1']); ln(mdl, 'PMSM/3', [S '/2']);
ln(mdl, 'PMSM/4', [S '/3']); ln(mdl, 'DC link V_dc/1', [S '/4']);
% feedback: i, omega, theta_e, Vdc
ln(mdl, [S '/5'], 'MTPA - field-weakening search/2'); ln(mdl, [S '/4'], 'MTPA - field-weakening search/3');
ln(mdl, [S '/4'], 'Voltage loop (7)/4');
ln(mdl, [S '/1'], [G '/2']); ln(mdl, [S '/2'], [G '/7']); ln(mdl, [S '/4'], [G '/8']);
ln(mdl, [S '/1'], [R '/2']);
ln(mdl, [S '/4'], [V '/7']);
ln(mdl, [S '/3'], 'Inverse Park dq-alphabeta/2'); ln(mdl, [S '/2'], 'Inverse Park dq-alphabeta/3'); ln(mdl, [S '/4'], 'SVPWM, double update/2');
ln(mdl, [S '/2'], [M '/1']);
% regulator model A, B into governor, regulator and scaling
ln(mdl, [M '/1'], [G '/9']); ln(mdl, [M '/3'], [G '/10']);
ln(mdl, [M '/1'], [R '/5']); ln(mdl, [M '/3'], [R '/6']);
ln(mdl, [M '/1'], [V '/5']); ln(mdl, [M '/2'], [V '/6']);
% stored values v(k-1), e(k-1), r(k-1), i(k-1), ||v^u(k-1)||, delta i_d
ln(mdl, [V '/1'], 'z^-1 v/1'); ln(mdl, [V '/2'], 'z^-1 e/1'); ln(mdl, [V '/3'], 'z^-1 vmag/1');
ln(mdl, [G '/1'], 'z^-1 r/1'); ln(mdl, [S '/1'], 'z^-1 i/1');
ln(mdl, 'Voltage loop (7)/2', 'z^-1 did/1');
ln(mdl, 'z^-1 did/1', 'Voltage loop (7)/2'); ln(mdl, 'z^-1 vmag/1', 'Voltage loop (7)/3');
ln(mdl, 'z^-1 r/1', [G '/3']); ln(mdl, 'z^-1 i/1', [G '/4']); ln(mdl, 'z^-1 e/1', [G '/5']); ln(mdl, 'z^-1 v/1', [G '/6']);
ln(mdl, 'z^-1 e/1', [R '/3']); ln(mdl, 'z^-1 v/1', [R '/4']);
ln(mdl, 'z^-1 e/1', [V '/3']); ln(mdl, 'z^-1 v/1', [V '/4']);
% logging
ln(mdl, 'PMSM/2', 'Te_log/1'); ln(mdl, 'PMSM/5', 'idq_log/1');
ln(mdl, [G '/2'], 'alpha_log/1'); ln(mdl, [V '/3'], 'vmag_log/1');
save_system(mdl);
fprintf('Model %s generated and saved.\n', mdl);
end

% ---------------------------------------------------------------- helpers
function add_sub(path, pos)
add_block('simulink/Ports & Subsystems/Subsystem', path, 'Position', pos);
delete_line(path, 'In1/1', 'Out1/1'); delete_block([path '/In1']); delete_block([path '/Out1']);
end

function in_ports(path, names)
for k = 1:numel(names)
    add_block('simulink/Sources/In1', [path '/' names{k}], 'Position', [20 40+60*(k-1) 50 60+60*(k-1)]);
end
end

function add_mfun(path, pos, code)
add_block('simulink/User-Defined Functions/MATLAB Function', path, 'Position', pos);
rt = sfroot;
ch = rt.find('-isa', 'Stateflow.EMChart', 'Path', path);
ch.Script = code;
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'SL');
if ~isempty(d), d.Scope = 'Parameter'; d.Tunable = false; end
end

function ln(sys, a, b)
add_line(sys, a, b, 'autorouting', 'on');
end

function s = pick(c, k)
s = c{k};
end
