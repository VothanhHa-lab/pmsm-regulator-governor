# Simulink block-diagram model of the governor study (v8 reference model)

**Status: RUN IN SIMULINK (MATLAB Online R2026b, 18 Dec 2026), nominal step tests only.**
`sl_compare` ran the 45 cases of `expected_python_v8.csv` (nine controllers, five speeds, 3 kHz,
seed 231, ode45 with zero-crossing detection). The output is `results/compare_simulink_python.csv`.
Against the Python reference with the measured Tightened back-off (0.91 V, 4.53 A;
`results/simulink_vs_python_v8_tightnew.csv`), overshoot agrees within 6e-6 N m, peak current within
1e-4 A and steady torque error within 2e-6 %, and t90 is shorter in Simulink by one recording
interval, 0.0128 ms, in every run. The four Tightened rows that differ in
`compare_simulink_python.csv` were compared with an older reference that used the v7 back-off
(8.2 V, 24 A); `expected_python_v8.csv` now holds the new values. Not run in Simulink: constrained
MPC, O-infinity governor, mismatch cases, other frequencies and seeds, vehicle scenarios.
`sl_run.m` now reshapes a To Workspace log saved as 2x1xN (found in the R2026b run).

## What the model contains (standard FOC layout, equations of the manuscript)

Top level of `pmsm_governor_v8.slx` (built by `build_pmsm_simulink.m`). Each block of the
paper's control-structure figure is one Simulink block with the same name, in the same order;
see `simulink_structure_v8.png`.

| Simulink block (top level) | Paper element | Block function | Rate |
|---|---|---|---|
| `T* (torque demand)` | torque demand, step T_a -> T_b at 0.1 s (Section IV-B) | Step | T_s |
| `MTPA - field-weakening search` | reference generator of Section III-B: smallest abs(i) meeting torque (4), abs(i) <= I_max, steady voltage <= 0.95 V_b, peak-power limit | `sl_mtpa` | T_s |
| `Voltage loop (7)` | field-weakening integrator (7), k_v = 600, threshold 0.95 V_b, current-circle clamp | `sl_refgen` | T_s |
| `Reference governor` | Algorithm 1: (1), Proposition 1 with (10)-(11), Lemma 1 (13), constraints (15) over N = N* (16); also one-step, tightened, ramp and scheduled-ramp variants | `sl_governor` | T_s |
| `Discrete regulator (8)` | DCVR (8): u(k) = v(k-1) + k_z B^-1 [e(k) - A e(k-1)], loop (9) | `sl_regulator` | T_s |
| `Voltage scaling` | scaling to 1.1 V_b (Section III-C); outputs v(k), stored error, abs(v^u(k)) to the voltage loop | `sl_scaling` | T_s |
| `Regulator model A(we), B(we) (6)` | ZOH model (6) at the measured speed (rounded to 5 rad/s) | `sl_model` | T_s |
| `z^-1 r`, `z^-1 i`, `z^-1 e`, `z^-1 v`, `z^-1 vmag`, `z^-1 did` | stored r(k-1), i(k-1), e(k-1), v(k-1), abs(v^u(k-1)), Delta i_d(k-1) | Unit Delay | T_s |
| `Inverse Park dq-alphabeta` | v_dq* -> v_alphabeta* at theta_e + 1.5 w_e T_s (angle advance to the middle of the application period) | `sl_ipark` | T_s |
| `SVPWM, double update` | SVPWM duties (min-max zero sequence) -> `Computation delay z^-1 (Assumption 1)` -> triangular carrier 1->0->1 over 2 T_s -> `d > carrier` (zero crossing) | `sl_svpwm`, Unit Delay, Relational Operator | T_s / continuous |
| `Inverter` | two-level inverter in abc, dead time as average phase error -sign(i_x) V_dc t_d / T_pwm (physical), phase currents held at the update instant | `sl_inverter` | continuous |
| `PMSM` | abc to dq, dq model (2)-(4), Integrators for i_dq and theta_e, dq to abc; constant speed | `sl_abc2dq`, `sl_motor`, `sl_dq2abc` | continuous |
| `DC link V_dc` | constant DC voltage (Table 2; V_dc -15 % case) | Constant | - |
| `Sensors: Clarke, Park, encoder` | current sensors i_abc and encoder theta_e, omega_m sampled at k T_s; Clarke abc -> alpha-beta; Park alpha-beta -> dq with the encoder angle; measurement noise of Table 2 (Python sequence from `noise/`); outputs i_dq, omega_m, theta_e, V_dc | ZOH, `sl_clarke`, `sl_park`, From Workspace | T_s |
| `Te_log`, `idq_log`, `alpha_log`, `vmag_log` | logged signals | To Workspace | T_s/n_rec, T_s |

Signal paths (FOC layout; diagram `simulink_structure_v8.png`): the measured i(k) goes to the governor and the regulator; omega_m
goes to the model block (6), the governor (scheduled ramp) and the modulator; A, B go to the
governor and the regulator; abs(v^u(k-1)) goes back to the voltage loop; v(k-1), e(k-1),
r(k-1), i(k-1) go to the governor through the unit delays. One deviation, kept on purpose so
that Simulink and Python see the same reference: the MTPA block takes the noise-free speed
(output `omega_m for reference generator` of the sensor block), as the Python step test
computes the demand once from the nominal speed. Feed it from `omega_m (measured)` to use the
measured speed instead.

Solver (default): variable-step ode45, RelTol = AbsTol = 1e-6, MaxStep = T_s/n_rec, with
zero-crossing detection on the block `d > carrier`, so each switching edge is located exactly.
Option: fixed-step ode4 with h = T_s/(64 n_rec) ≈ 0.20 µs at 3 kHz (n_rec = 13), selected by
`SL.solver = 'fixed'` or the 8th argument of `sl_run`. Do not use a coarser fixed step (see the
Octave check below).
Timing (unchanged): i(k) sampled at k T_s → v(k) computed → duties of v(k) applied over [(k+1) T_s, (k+2) T_s) (Assumption 1).

Controllers available (`sl_setup` name): DCVR, Proposed, One-step, Tightened, Conditioning AW,
d-priority AW, Ramp 120 kA/s, Ramp 400 kA/s, Scheduled ramp. Plant cases: Nominal, Rs+50%,
L±20%, L−30%, Lq−20%, psi−10/−15/+5%, Hot, Vdc−15%. Not in Simulink: constrained MPC, O∞
governor, saturation cases, vehicle scenarios (Python only).

## How to run (MATLAB R2021a or later with Simulink)

1. Copy the whole `pmsm_governor_rebuild_matlab` folder; `cd` into its `simulink` subfolder.
2. Build the model once:
   ```matlab
   addpath(pwd); addpath(fullfile(pwd, '..'));
   SL = sl_setup('Proposed', 3, 8000, 88, 220, 231); assignin('base', 'SL', SL);
   build_pmsm_simulink;          % creates and saves pmsm_governor_v8.slx
   ```
3. One run with metrics:
   ```matlab
   m = sl_run('Proposed', 3, 8000, 88, 220, 231)
   m = sl_run('DCVR', 3, 8000, 88, 220, 231)
   ```
   `sl_run` rebuilds `SL` for each case; the model reads everything from `SL`.
4. Full comparison with the Python reference (45 runs, 3 kHz, seed 231; run time in Simulink not yet known):
   ```matlab
   T = sl_compare();             % writes compare_simulink_python.csv
   ```
5. Send back `compare_simulink_python.csv` and any error message. Expected agreement, from the
   converged Octave emulation: overshoot within about 0.3 N m, t90 within 0.05 ms, peak current
   within 2 A. Larger differences indicate an error in the model or a solver setting.
6. Optional check of the fixed-step option:
   `m = sl_run('Proposed', 3, 8000, 88, 220, 231, 'Nominal', 'fixed')`.

If the build fails at `add_mfun` (Stateflow API differences between releases), open the
MATLAB Function block named in the error and paste the two lines given in
`build_pmsm_simulink.m` for that block; set the data `SL` to scope *Parameter*.

## Reference values (Python, v8 model, 3 kHz, seed 231, up step 88 → 220 N m)

Full table: `expected_python_v8.csv`. Selected rows:

| Controller | r/min | Overshoot (N m) | t90 (ms) | Peak current, PWM-period average (A) |
|---|---|---|---|---|
| DCVR | 1500 | 0.86 | 1.36 | 435.8 |
| DCVR | 8000 | 35.52 | 1.32 | 877.4 |
| Proposed | 8000 | 3.58 | 2.62 | 775.0 |
| Tightened | 8000 | 3.12 | 5.18 | 771.3 |
| Conditioning AW | 8000 | 24.06 | 1.37 | 837.2 |
| Scheduled ramp | 8000 | 3.17 | 2.58 | 775.3 |

## Octave emulation of this diagram (`sl_blockcheck.m`)

FOC layout: inverse Park + SVPWM and Clarke + Park replace the former combined modulator and
abc/dq blocks. They are algebraically the same operations; an Octave check on 2000 random
inputs gave a maximum difference of 0 in duties and dq currents, so the numbers below hold.

Same block functions, called in the order of Fig. 2 (sensors, T*, MTPA/FW, voltage loop (7),
model (6), governor, regulator (8), scaling, modulator, computation delay, carrier compare,
inverter in abc, PMSM with Park transforms), same unit delays, fixed-step RK4 with `sub`
sub-steps per log sample (h = T_s/(n_rec sub)). 3 kHz, 8000 r/min, seed 231, step 88 -> 220 N m.
Run in Octave 11 in the container, 2026-12-17.

Restructured diagram (current files):

| Case | sub (h) | Overshoot (N m) | t90 (ms) | Peak current (A) |
|---|---|---|---|---|
| DCVR | 32 (0.40 us) | 35.73 | 1.308 | 879.0 |
| DCVR, Python | exact edges | 35.52 | 1.32 | 877.4 |
| Proposed | 32 (0.40 us) | 3.66 | 2.590 | 775.4 |
| Proposed, Python | exact edges | 3.58 | 2.62 | 775.0 |

Step-size study (earlier diagram with the same timing; block order before the restructure):
DCVR 36.33 / 1.308 / 880.9 at sub 8 (1.6 us) and 35.68 / 1.308 / 877.3 at sub 64 (0.20 us);
Proposed 5.16 / 2.667 / 783.4 at sub 8, 3.67 / 2.590 / 775.5 at sub 32, 3.76 / 2.590 / 775.0 at sub 64.
With a 1.6 us step the switching edges move by up to one step and the governed overshoot is
1.6 N m too high; from 0.4 us down the emulation agrees with Python within about 0.2 N m,
0.03 ms and 1.6 A. This is why the Simulink default uses zero-crossing detection and the
fixed-step option uses 0.2 us. The emulation checks the block functions, their order and the
timing of the diagram; it does not check that Simulink builds and runs the generated model.
