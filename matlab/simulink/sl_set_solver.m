function sl_set_solver(mdl, SL)
%SL_SET_SOLVER Solver of the model: SL.solver = 'variable' (default) or 'fixed'.
%   variable: ode45 with zero-crossing detection on the block 'd > carrier', so every
%             switching edge of the PWM is located exactly, as in the Python plant.
%   fixed   : ode4 with step SL.h = Ts/(64 nrec); edges are rounded to the step, which the
%             Octave check showed to change the metrics (see README_SIMULINK.md).
if isfield(SL, 'solver') && strcmpi(SL.solver, 'fixed')
    set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', 'SL.h');
else
    set_param(mdl, 'SolverType', 'Variable-step', 'Solver', 'ode45', 'MaxStep', 'SL.Ts/SL.nrec', ...
        'RelTol', '1e-6', 'AbsTol', '1e-6', 'ZeroCrossControl', 'UseLocalSettings', ...
        'ZeroCrossAlgorithm', 'Adaptive', 'MaxConsecutiveZCs', '100000');
end
end
