function build_simulink_model(name, f_khz, n_rpm)
%BUILD_SIMULINK_MODEL Create a Simulink model of one torque step test.
%   The model runs at the controller update period Ts with a fixed-step discrete solver.
%   One MATLAB Function block ("drive_update") holds the plant and controller state and
%   calls the same functions as run_simulation.m (plant_advance, baseline_controller,
%   modulator), so the Simulink and script results coincide for the same noise.
%   NOT RUN: no MATLAB/Simulink licence was available for the rebuild; the script has
%   only been checked statically. Test with: build_simulink_model('Proposed', 3, 8000)
%   then sim('pmsm_governor_step').
if nargin < 1, name = 'Proposed'; end
if nargin < 2, f_khz = 3; end
if nargin < 3, n_rpm = 8000; end
mdl = 'pmsm_governor_step';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); open_system(mdl);
Ts = 1/(2*f_khz*1e3);
set_param(mdl, 'Solver', 'FixedStepDiscrete', 'FixedStep', num2str(Ts, 17), 'StopTime', '0.2');
add_block('simulink/Sources/Digital Clock', [mdl '/Clock'], 'SampleTime', num2str(Ts, 17), ...
    'Position', [40 90 80 120]);
add_block('simulink/User-Defined Functions/MATLAB Function', [mdl '/drive_update'], ...
    'Position', [160 70 320 150]);
cfg = sprintf('''%s'', %g, %g', name, f_khz, n_rpm);
code = sprintf([ ...
 'function [Te, id, iq, alpha] = drive_update(t)\n' ...
 '%%#codegen\n' ...
 'coder.extrinsic(''drive_update_step'');\n' ...
 'Te = 0; id = 0; iq = 0; alpha = 0;\n' ...
 '[Te, id, iq, alpha] = drive_update_step(t, %s);\n'], cfg);
rt = sfroot; blk = rt.find('-isa', 'Stateflow.EMChart', 'Path', [mdl '/drive_update']);
blk.Script = code;
names = {'Te', 'id', 'iq', 'alpha'};
for k = 1:4
    add_block('simulink/Sinks/To Workspace', [mdl '/' names{k} '_log'], 'VariableName', names{k}, ...
        'SaveFormat', 'Timeseries', 'Position', [420 40+50*(k-1) 500 70+50*(k-1)]);
    add_line(mdl, sprintf('drive_update/%d', k), [names{k} '_log/1']);
end
add_line(mdl, 'Clock/1', 'drive_update/1');
save_system(mdl);
fprintf('Created %s.slx (not yet simulated in this rebuild).\n', mdl);
end
