# Figures of manuscript v20 (common style)

All result figures redrawn in one style at the authors' request (2026-12-18): Times New Roman, all text black,
data lines keep their colours (red DCVR, green proposed governor, blue scheduled ramp, black MPC, grey O-inf governor),
legends, panel letters, operating conditions and value labels inside the axes, thin black leader lines.
PDF + SVG + PNG (600 dpi). The IEEE Access template colours of the manuscript are unchanged.

- `code/make_traces_v20.py` re-runs the seed-231 traces (and the seed-1 design-study runs) of the v8 model for
  Figs. 3, 5, 6 and 10. The re-run reproduces the archived metrics exactly (for example DCVR 35.52 N m and 877.4 A,
  governor 3.58 N m and 775.0 A at 8000 r/min; vehicle Tov and Ipk of `results/v8/v8_vehicle_final.csv`).
- `code/plot_figures_v20.py TRACES.pkl` draws Figs. 3, 5-10 (Figs. 7-9 from `results/v8` only).
- Figs. 1, 2 and 4 (block diagrams) are the earlier vector drawings with their text set to black.

| Manuscript | File |
|---|---|
| Fig. 1 | fig_struct.pdf |
| Fig. 2 | fig_gov.pdf |
| Fig. 3 | fig_design_v8 |
| Fig. 4 | fig_simulink_structure.pdf |
| Fig. 5 | fig_trace_v8 |
| Fig. 6 | fig_dq_trajectory_v8 |
| Fig. 7 | fig_speed_sweep_v8 |
| Fig. 8 | fig_trade_v8 |
| Fig. 9 | fig_param_overshoot (supersedes `figures_v8/fig_param_overshoot`) |
| Fig. 10 | fig_vehicle_v8 |
