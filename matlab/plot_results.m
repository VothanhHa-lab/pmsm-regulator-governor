function plot_results(n_rpm)
%PLOT_RESULTS Torque, currents and governor step for one seed (cf. Fig. 4), DCVR vs
%   proposed governor at 3 kHz. Group figure rules: Times New Roman, white background,
%   light grid, 1.5 pt lines; red, green, blue, black.
if nargin < 1, n_rpm = 8000; end
a = run_simulation('DCVR', 3, n_rpm, 88, 220, 231);
b = run_simulation('Proposed', 3, n_rpm, 88, 220, 231);
f = 0.2e-3; ts = 0.1;
F = @(o, x) conv(x, ones(1, round(f/(o.t(2)-o.t(1))))/round(f/(o.t(2)-o.t(1))), 'same');
fig = figure('Color', 'w', 'Units', 'centimeters', 'Position', [2 2 18 12]);
set(fig, 'DefaultAxesFontName', 'Times New Roman', 'DefaultAxesFontSize', 9, ...
    'DefaultTextFontName', 'Times New Roman', 'DefaultLineLineWidth', 1.5);
sel = @(o) o.t >= ts - 1e-3 & o.t <= ts + 15e-3;
panels = {'Te', 'Torque (N m)'; 'iq', 'i_q (A)'; 'id', 'i_d (A)'};
for p = 1:3
    subplot(2, 2, p); hold on; grid on; box on;
    xa = (a.t(sel(a)) - ts)*1e3; xb = (b.t(sel(b)) - ts)*1e3;
    ya = F(a, a.(panels{p,1})); yb = F(b, b.(panels{p,1}));
    plot(xa, ya(sel(a)), '-', 'Color', [1 0 0]);
    plot(xb, yb(sel(b)), '--', 'Color', [0 0 1]);
    xlabel('Time after step (ms)'); ylabel(panels{p,2});
    if p == 1, legend('DCVR', 'Proposed', 'Location', 'southeast'); end
end
subplot(2, 2, 4); hold on; grid on; box on;
s = b.t_ctrl >= ts - 1e-3 & b.t_ctrl <= ts + 15e-3;
stairs((b.t_ctrl(s) - ts)*1e3, b.alpha(s), '-', 'Color', [0 0.6 0]);
xlabel('Time after step (ms)'); ylabel('\alpha^*'); ylim([-0.05 1.05]);
print(fig, sprintf('fig_step_%d_matlab.pdf', n_rpm), '-dpdf');
print(fig, sprintf('fig_step_%d_matlab.png', n_rpm), '-dpng', '-r600');
end
