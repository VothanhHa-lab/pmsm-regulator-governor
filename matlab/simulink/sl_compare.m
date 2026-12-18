function T = sl_compare()
%SL_COMPARE Run the Simulink model for the cases in expected_python_v8.csv and print the
%   differences to the Python reference (v8 model, 3 kHz, seed 231, noise from Python).
here = fileparts(mfilename('fullpath'));
E = readtable(fullfile(here, 'expected_python_v8.csv'), 'TextType', 'string');
T = E; T.over_sl = nan(height(E), 1); T.t90_sl = T.over_sl; T.ipk_avg_sl = T.over_sl; T.Terr_sl = T.over_sl;
for k = 1:height(E)
    m = sl_run(char(E.name(k)), E.f(k), E.n(k), E.Ta(k), E.Tb(k), E.seed(k));
    T.over_sl(k) = m.over; T.t90_sl(k) = m.t90; T.ipk_avg_sl(k) = m.ipk_avg; T.Terr_sl(k) = m.Terr;
end
T.d_over = T.over_sl - T.over; T.d_t90 = T.t90_sl - T.t90; T.d_ipk = T.ipk_avg_sl - T.ipk_avg;
disp(T(:, {'name','n','over','over_sl','d_over','t90','t90_sl','d_t90','ipk_avg','ipk_avg_sl','d_ipk'}));
writetable(T, fullfile(here, 'compare_simulink_python.csv'));
fprintf('max |d_over| = %.2f N m, max |d_t90| = %.3f ms, max |d_ipk| = %.1f A\n', ...
    max(abs(T.d_over)), max(abs(T.d_t90)), max(abs(T.d_ipk)));
end
