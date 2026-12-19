# RESEARCH_LOG — rebuild of the IEEE Access v7 governor simulations

## 2026-12-17 — Phase 1: Python rebuild and Table 4 reproduction (Python, container)
- Done: plant (IPMSM dq + switching inverter, RK4 between edges, dead time, optional saturation), DCVR, governors (one-step, N-step, tightened, O-inf), baselines (conditioning AW, d-priority AW, ramps 120/400 kA/s, scheduled ramp, CVPI, constrained MPC), metrics as in Section IV-B. Code: `code/`.
- Run: 2800 step runs (Python 3, numpy/scipy, 4 processes, 228 s), 3 kHz main grid plus DCVR/Proposed at 2 and 5 kHz, seeds 231-240, up and down steps; 0 divergent. Data: `results/step_main.csv`; paper values parsed from the PDF: `results/paper_table4.csv`.
- Result: Table 4 is reproduced (70 cells: overshoot MAE 0.08 N m, t90 MAE 0.004 ms, ipk_avg MAE 1.0 A) only with a two-update computation delay and the precursor-code dead-time scaling ("replica"). With the manuscript's one-update delay the MAE is 10.9 N m.
- Decision (user): the two-update delay, as in the code, is the correct model; it is the reference configuration for all tables, figures and the MATLAB/Simulink version.
- Open: dead-time error scaling Vdc*td/Ts_half (2x physical) still unexplained; O-inf bank (46 speeds) not built; Tables 5-6 and vehicle scenarios V1-V3 not run.

## 2026-12-17 — Phase 2: MATLAB port (Octave in container, Octave on the user's Mac)
- Files: `matlab/` (init_parameters, run_simulation, proposed_controller, baseline_controller, performance_metrics, plot_results, build_simulink_model, drive_update_step, ...), copied to the user's folder "0 IEEE Accees/pmsm_governor_rebuild_matlab".
- Run (Octave 11.3 on the user's MacBook, seed 231, 8000 r/min, 3 kHz, delay 2): DCVR 76.59 N m / 1.385 ms / 961.96 A; Proposed 4.17 N m / 2.923 ms / 792.54 A; Terr 0.227 %. Matches the Python rebuild and v7.
- NOT run: Simulink. The Mac has no MATLAB; `build_simulink_model.m` is untested. The model is a wrapper (Clock -> MATLAB Function calling drive_update_step -> To Workspace); motor and inverter are not Simulink blocks. Known gaps: one log sample per update (nrec = 1), dq_ref called without Vdc in init_state, no metrics step for the Simulink log.
- Added on the Mac (by the session there): plot_step_labeled.m and fig_step_{8000,4000}_labeled.{pdf,png}.

## 2026-12-17 — Phase 3: manuscript figures (Python, container)
- Files: `figures/` fig_transient_8000rpm, fig_dq_trajectory_8000rpm, fig_speed_sweep_3kHz, fig_delay_effect (PDF, SVG, PNG 600 dpi); captions, placement and remarks in `figures/FIGURES.md`.
- Style: red/green/blue/black, 1.5 pt, grid, labelled axes with units; font Nimbus Roman (Times clone; Times New Roman not installed in the container).

## 2026-12-17 — Phase 4: two-update-delay predictor for the governor
- Change: `controllers.py` DCVR(pred="d2") with the predictor derived by the theory thread (N* = 21); "Proposed d2", "Tightened d2" in `experiments.py`. The default (pred="d1", N = 11) is unchanged, so earlier results stay reproducible.
- Run: 200 runs, 3 kHz, 5 speeds, up/down, seeds 231-240, delay 2, 22 s, 0 divergent. Data: `results/step_governor_d2.csv`.
- Result (up-step means): identical to d1 except 4000 r/min (overshoot 10.98 -> 10.34 N m). Governed peak at 10000 r/min is 844 A > Ig = 840 A for both predictors.
- Next: rerun Tables 5-6 with pred="d2"; build O-inf bank; MPC and O-inf in the main grid; Simulink run on a machine with MATLAB.

## 2026-12-17 — Phase 5: v8 reference model, Tables 4–7 and figures (Python, container)
- Decision (user, final): one-update computation delay + physical dead-time error. Supersedes the two-update choice of Phase 1–4.
- Done: retuned MPC (Np = 4, λ = 1.0) and ramp schedule (800/800/140/140/200 kA/s) on dev seeds 1–3 (`code/v8_stage1.py`); O∞ bank rebuilt (46 speeds, 2112–11776 rows, 432 s). Tables 4–6: 4920 runs (`code/v8_stage2.py`), 0 divergent. Table 7: 56 runs (`code/v8_vehicle.py`), 0 divergent; V3 rerun with full torque from 0.5 s (first run applied it at t = 0, outside the T_ov window).
- Results: see `results/v8/KHAC_BIET_v8_v7.md` and `results/v8/table*_v8_vs_v7.csv`. Key: DCVR 8000 r/min 35.7 N m (v7 76.4); governor 3.7 N m, 2.63 ms, 775 A; 1500 r/min overshoot 14.9 → 0.9 N m; Sat800 no longer diverges; governor ψ_f+5 % at 6000 r/min 32.6 N m (new weak point); O∞ stalls in Table 6 and fails in V3 (381.6 N m, slip 373 %).
- Figures: `figures_v8/` (trace, dq trajectory, speed sweep, trade-off, vehicle) + `FIGURES_v8.md`; trade-off figure redrawn with a marker key (direct labels overlapped).
- Open: ψ_f+5 % case vs Corollary 1; O∞ fallback; ramp-schedule grid edge (800 kA/s); V2 I_pk reflects ripple at the voltage limit.

## 2026-12-17 — Phase 6: Simulink block-diagram model (code check + Octave emulation; NOT run in Simulink)
- Done: `matlab/simulink/` — script-built model `pmsm_governor_v8` (`build_pmsm_simulink.m`), block functions `sl_*.m`, `sl_setup.m`, `sl_run.m`, `sl_compare.m`, Python noise sequences `noise/`, reference numbers `expected_python_v8.csv`, `README_SIMULINK.md`.
- Solver: default changed to variable-step ode45 with zero-crossing detection on the PWM comparator (exact switching edges); fixed-step ode4 kept as option (`SL.solver = 'fixed'`).
- Octave emulation (`sl_blockcheck.m`, fixed-step RK4, 8 sub-steps per log sample): DCVR 36.33 N m / 1.308 ms / 880.9 A vs Python 35.52 / 1.32 / 877.4; Proposed 5.16 / 2.667 / 783.4 vs 3.58 / 2.62 / 775.0. Convergence (sub = 32/64, h = 0.4/0.2 µs): DCVR 35.68 / 1.308 / 877.3, Proposed 3.76 / 2.590 / 775.0, i.e. within 0.2 N m, 0.03 ms, 0.5 A of Python. Default Simulink solver set to ode45 + zero crossing; fixed-step option h = Ts/(64 nrec).
- Open: run in MATLAB/Simulink (user's other machine) and compare with `expected_python_v8.csv`.

## Phase 7 (2026-12-17): Simulink model restructured to the paper's Fig. 2; extra macros
- Done: build_pmsm_simulink.m rewritten so each block of Fig. 2 is one top-level block (T*, MTPA/FW search, voltage loop (7), reference governor, discrete regulator (8), voltage scaling, model A(we),B(we) (6), double-update PWM with computation delay z^-1, inverter in abc with dead time, PMSM (2)-(4) with Park transforms, sensors abc/dq with noise). New block functions sl_mtpa, sl_model, sl_regulator, sl_scaling, sl_abc2dq, sl_dq2abc; sl_inverter now works in abc. Diagram: matlab/simulink/simulink_structure_v8.png.
- Check (Octave 11, block emulation, sub 32): DCVR 35.73 N m / 1.308 ms / 879.0 A (Python 35.52 / 1.32 / 877.4); Proposed 3.66 / 2.590 / 775.4 (Python 3.58 / 2.62 / 775.0). NOT run in Simulink.
- Extra macros for v9/v10: results/v8/macros_extra.csv, design_study_v8.csv, figures_v8/fig_design_v8. Back-off measured (UvOne 0.91 V, UiOne 4.53 A, 99.9th pct) is far below the v7 back-off 8.2 V / 24 A kept for the Tightened runs.
- Open: run in Simulink on the user's machine; decide whether to rerun Tightened with the measured back-off.
- 2026-12-17 (later): Simulink model laid out as standard FOC (inverse Park, SVPWM, Clarke, Park, encoder blocks; new sl_ipark, sl_svpwm, sl_clarke, sl_park, numerically identical to the former blocks). Figs 4 (fig_trace_v8) and 6 (fig_speed_sweep_v8) redrawn with value labels. macros_extra.csv trace values corrected to the plotted filters (1 ms torque, PWM-period currents) and tuned MPC: TPkDv 254.1, TPkGo 222.2, TPkMp 217.6 N m, IdMinDv -824.9, IdMinGo -718.7, IqMaxDv 357.4, IqMaxGo 310.4 A.

## Phase 8 — Tightened governor rerun with measured back-off (2026-12-17)
- Done: every Tightened case rerun with tV = 0.91 V (j >= 1), tI = 4.53 A (99.9th pct of the one-step prediction update, dev seeds 1-3; macros_extra.csv UvOne/UiOne). Same seeds as before. Python, code/v8_tight_rerun.py, 490 step runs + 8 vehicle runs, 3 min on 4 cores.
- Files: results/v8/v8_steps.csv and v8_vehicle_final.csv now hold the new rows as 'Tightened' and the old ones as 'Tightened (v7 back-off)' (8.2 V / 24 A). table4/6(both)/7 csvs updated the same way, with an extra 'Tightened (v7 back-off)' row block. fig_trade_v8 redrawn (v3). init_parameters.m P.tV/P.tI updated; zip pmsm_governor_matlab_simulink_v8-4.zip. Pre-merge copies kept in the analysis cache (pre_tight_backup).
- Result: with the measured back-off the Tightened governor is practically the Proposed governor.
  - Table 4 (8000 r/min, up step): 3.68 N m, t90 2.63 ms (old 3.07 N m, 5.18 ms). At 6000: 3.15 N m, 2.98 ms (old 2.71, 6.44).
  - Table 6: runs with any held update fell from 237 to 70 of 490. psi+5 % at 6000 r/min is unchanged: 34.6 N m, 561 held updates (Assumption 2 violated).
  - Vehicle: within 2e-4 of Proposed in every metric (V2 busy 0.02 %, V3 busy 0.11 %; old 1.94 %, 1.27 %).
- Open: table7 Proposed V3_Ipk shows 795 A while seed 231 of v8_vehicle_final gives 796.07 A (new Tightened row shows 796). Check which source the Proposed row used.
- Next: manuscript thread updates the Tightened text (no longer "conservative"; same as Proposed).

## 2026-12-18 Fig. 9 (overshoot against parameter error), manuscript v19
- Done: `code/plot_param_overshoot.py` draws Fig. 9 from archived v8 results (no new run); data in `results/v8/param_overshoot_data.csv`; figure in `figures_v8/fig_param_overshoot.{pdf,svg,png}`.
- Check: the script reproduces the 80 plotted means exactly (max difference 0).

## 2026-12-18 Figure redraw in a common style (manuscript v20)
- Done: `code/make_traces_v20.py` (seed-231 traces, re-run of the v8 model; the original plotting scripts and traces were not archived) and `code/plot_figures_v20.py` (all result figures). Output in `figures_v20/`.
- Check: re-run metrics equal the archived ones (steps, vehicle and design study), so the redrawn figures show the same runs.
- Style: text black, legends and labels inside the axes; template colours of the manuscript kept.
