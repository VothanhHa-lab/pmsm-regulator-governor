%MAIN_STEP_TABLE Main upward torque step (Table 4, 3 kHz rows of DCVR and Proposed),
%   seeds 231-240, five speeds. Writes results_step_matlab.csv. About 1-2 min per
%   controller and speed in MATLAB; slower in Octave.
P = init_parameters(); cfg = P.cfg;          % 'replica' timing by default
names = {'DCVR', 'Proposed'}; speeds = [1500 4000 6000 8000 10000]; seeds = 231:240;
fid = fopen('results_step_matlab.csv', 'w');
fprintf(fid, 'name,n,seed,delay,deadtime_ref,over,t90,ipk,ipk_avg,Tss,Terr,fsw\n');
for a = 1:numel(names)
    for n = speeds
        for s = seeds
            o = run_simulation(names{a}, 3, n, 88, 220, s, cfg); m = o.metrics;
            fprintf(fid, '%s,%d,%d,%d,%s,%.4f,%.4f,%.2f,%.2f,%.3f,%.4f,%.4f\n', names{a}, n, s, ...
                cfg.delay, cfg.deadtime_ref, m.over, m.t90, m.ipk, m.ipk_avg, m.Tss, m.Terr, m.fsw);
        end
        fprintf('%s %d r/min done\n', names{a}, n);
    end
end
fclose(fid);
