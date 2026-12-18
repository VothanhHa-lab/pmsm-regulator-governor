function [m, out] = sl_run(name, f_khz, n_rpm, Ta, Tb, seed, case_name, solver)
%SL_RUN Run one torque step in the Simulink model and compute the Section IV-B metrics.
%   Example: m = sl_run('Proposed', 3, 8000, 88, 220, 231)
%            m = sl_run('Proposed', 3, 8000, 88, 220, 231, 'Nominal', 'fixed')   % ode4 option
if nargin < 7, case_name = 'Nominal'; end
here = fileparts(mfilename('fullpath')); addpath(here); addpath(fullfile(here, '..'));
SL = sl_setup(name, f_khz, n_rpm, Ta, Tb, seed, case_name);
if nargin >= 8, SL.solver = solver; end
assignin('base', 'SL', SL);
mdl = 'pmsm_governor_v8';
if ~bdIsLoaded(mdl)
    if exist(fullfile(here, [mdl '.slx']), 'file'), load_system(fullfile(here, mdl));
    else, build_pmsm_simulink(mdl); end
end
sl_set_solver(mdl, SL);
tic; so = sim(mdl); wall = toc;
Te = so.get('Te_log'); idq = so.get('idq_log');
if ndims(idq) == 3, idq = permute(idq, [3 1 2]); idq = idq(:, :); end   % To Workspace may log 2x1xN (fix reported from the R2026b run)
Te = Te(:);
n = numel(Te);
out.t = (0:n-1)*SL.Ts/SL.nrec; out.Te = Te(:).'; out.id = idq(:, 1).'; out.iq = idq(:, 2).';
out.alpha = so.get('alpha_log').'; out.vmag = so.get('vmag_log').';
out.nrec = SL.nrec; out.Ts = SL.Ts; out.fsw = NaN; out.T_dem = SL.T_dem;
m = performance_metrics(out, SL.ts);
m.wall_s = wall; m.noise_from_python = SL.noise_src;
fprintf('%-16s %5d r/min seed %d: over %.2f N m, t90 %.3f ms, ipk_avg %.1f A, Terr %.2f %%, %.1f s\n', ...
    name, n_rpm, seed, m.over, m.t90, m.ipk_avg, m.Terr, wall);
end
