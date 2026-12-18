# MATLAB/Simulink port of the rebuilt simulation (IEEE Access, v8 reference model)

**Simulink block-diagram model (motor, inverter with dead time, PWM, DCVR, governor, one-update delay): see `simulink/README_SIMULINK.md`.** The single-block model of step 5 below is an earlier, simpler version kept for reference.

Run order (MATLAB R2020b or newer; Octave 8.4 also runs the .m scripts):
1. `P = init_parameters();`  parameters (Table 2, 3) and timing configuration P.cfg
2. `out = run_simulation('Proposed', 3, 8000, 88, 220, 231); out.metrics`  one step test
3. `main_step_table`  DCVR and Proposed at 3 kHz, 5 speeds, seeds 231-240 -> results_step_matlab.csv
4. `plot_results(8000)`  figure as PDF and 600-dpi PNG
5. `build_simulink_model('Proposed', 3, 8000); out = sim('pmsm_governor_step');`  Simulink model

Status (2026-12-17): steps 1-2 checked in Octave 8.4 with the v7 timing (delay 2): DCVR 76.6 N m / 1.38 ms / 962 A and
Proposed 4.2 N m / 2.92 ms / 793 A at 8000 r/min, seed 231 (manuscript v7: 76.4/1.40/961 and
4.2/2.95/793). Expected with the v8 default (delay 1): see `simulink/expected_python_v8.csv`. Step 5 not yet run in Simulink.

Default (v8 reference, user decision 2026-12-17): P.cfg.delay = 1, P.cfg.deadtime_ref = 'pwm' (Assumption 1, physical dead time).
P.cfg.delay = 2 with 'update' reproduces the v7 numbers (precursor-code timing) and is kept only for comparison.
