# Data dictionary (results/v8)

All quantities are from simulation with the v8 reference model (one-update computation delay, physical dead time, 3 kHz unless stated). Units are SI unless stated. Each row of a raw file is one run; divergent runs are kept (`div` = 1).

Seeds: 1–3 for development and tuning, 231–240 for the step tests, 231–233 for the vehicle scenarios (V1: 231–232).

## `v8_steps.csv` — torque-step tests (Tables 4–6), 5410 runs

| Column | Meaning | Unit |
|---|---|---|
| `name` | Controller: `DCVR` (unmodified regulator), `Proposed` (N-step governor), `One-step` (Proposition 1, one-step governor), `Tightened` (back-off 0.91 V / 4.53 A, measured), `Tightened (v7 back-off)` (8.2 V / 24 A), `Conditioning AW`, `d-priority AW`, `Ramp 120 kA/s`, `Ramp 400 kA/s`, `Scheduled ramp`, `O-inf governor`, `CVPI` (complex-vector PI), `Constrained MPC` | – |
| `f` | PWM frequency | kHz |
| `n` | Motor speed, held constant | r/min |
| `seed` | Random seed (initial rotor angle, measurement noise) | – |
| `cfg` | Model configuration (`v8`) | – |
| `tag` | Test group: `T4` (Table 4, 3 kHz), `T4f` (Table 4, 2 and 5 kHz, DCVR and Proposed), `T5` (Table 5), `T6` (Table 6) | – |
| `case` | Plant case: `Nominal`, `Rs+50%`, `L+20%`, `L-20%`, `L-30%` (L_d and L_q), `Lq-20%`, `psi-10%`, `psi-15%`, `psi+5%`, `Hot` (ψ_f −10 %, R_s +40 %), `Vdc-15%`, `Sat3000`/`Sat1500`/`Sat800` (magnetic saturation with I_s in A). The controllers always use the nominal model | – |
| `Ta`, `Tb` | Torque demand before and after the step at t = 0.1 s (`Tb > Ta`: up step) | N·m |
| `Tb_eff` | Torque the reference generator can deliver for `Tb` at this speed and DC voltage | N·m |
| `delay` | Computation delay in updates (1 for all v8 runs) | – |
| `dtref` | Dead-time error reference (`pwm`: physical, V_dc·t_d/T_pwm) | – |
| `idr_end`, `iqr_end` | Final d- and q-axis current demand | A |
| `div` | 1 if the run diverged (current magnitude above 5000 A or a numerical error); metrics are then empty | – |
| `t90` | Rise time from the step to 90 % of the torque change, torque filtered by a 1 ms centred moving average | ms |
| `over` | Overshoot of the filtered torque beyond the steady value after the step | N·m |
| `ipk` | Peak sampled current magnitude after the step | A |
| `ipk_avg` | Peak of the current magnitude averaged over one PWM period | A |
| `Tss` | Mean torque over 0.17–0.199 s | N·m |
| `T0` | Mean torque over 0.08–0.099 s (before the step) | N·m |
| `Tstd` | Standard deviation of torque over 0.17–0.199 s (ripple) | N·m |
| `Terr` | abs(Tss − model torque of the final demand) / model torque | % |
| `fsw` | Mean device switching frequency | kHz |
| `hold` | Updates at which a constraint was already violated at α = 0 (the governor holds the reference) | count |
| `stall` | Updates with α = 0 | count |
| `scaled` | Updates at which the regulator output exceeded 1.1 V_b and was scaled | count |
| `rows` | Rows of the O∞ set used at the last update (O∞ governor only) | count |

## `v8_vehicle_final.csv` — vehicle scenarios (Table 7)

`v8_vehicle.csv` and `v8_vehicle_V3.csv` are the outputs of the first vehicle run (V3 there applied the full torque at t = 0, outside the evaluation window, and was re-run); `v8_vehicle_final.csv` is the file used for Table 7 and contains the `Tightened` rows of the measured back-off.

| Column | Meaning | Unit |
|---|---|---|
| `name`, `seed`, `div` | As above | – |
| `scen` | `V1` urban driving, `V2` uphill overtaking, `V3` wet road | – |
| `Tov` | Largest excess of the 1 ms filtered torque over the maximum torque reference of the preceding 20 ms (V1: trace sampled at 1 ms) | N·m |
| `Ipk` | Peak current magnitude averaged over one PWM period | A |
| `Terms` | RMS error between the 1 ms filtered torque and the torque reference | N·m |
| `busy` | Updates with α < 1 | % |
| `lam_pk` | Peak wheel slip | % |
| `v_rmse_kmh` | RMS vehicle-speed tracking error (V1 only) | km/h |
| `t130` | Time from the full-torque demand at 0.5 s to 130 km/h (V2 only) | s |
| `wall_s` | Wall-clock time of the run | s |

## Development and design data (seeds 1–3)

| File | Content |
|---|---|
| `dev_tuning.csv` | Step runs used to tune the constrained MPC (`tag` = `mpc_<Np>_<lambda>`) and the ramp slopes of the scheduled ramp (`tag` = `ramp_<kA/s>`, run as a fixed ramp); columns as in `v8_steps.csv` |
| `v8_tuning.json` | Chosen MPC horizon `Np` = 4 and weight `lam` = 1.0 (with criterion `J`), ramp slope per speed (kA/s) |
| `design_study_v8.csv` | Design study of V_g and k_z at 8000 and 1500 r/min (`tag`: `VgA/B/C` = V_g 0.97/1.0/1.1 V_b; `KzA/B/C` = k_z 0.15/0.25/0.5 at 1500 r/min; `HKzA/B/C` = k_z 0.15/0.25/0.5 governed at 8000 r/min); columns `over`, `t90`, `ipk_avg`, `hold`, `div` as above |
| `macros_extra.csv` | Single values quoted in the text (`macro`, `value`, `note` with unit and source). The note of `UvOne` still says the back-off is not used; since the re-run of the tightened governor it is |

## `python_timing_v8.csv` — host execution time (Table 9)

| Column | Meaning | Unit |
|---|---|---|
| `controller` | Controller timed | – |
| `calls` | Calls of `control()` in the run (the first 200 are excluded from the statistics) | count |
| `median_us`, `p99_us` | Median and 99th percentile of the time per call | µs |
| `overshoot_Nm` | Torque overshoot of the timed run (check against `v8_steps.csv`) | N·m |
| `setup` | Test conditions (written by hand; the script writes `oinf_rows` instead) | – |

## Aggregated tables

| File | Content |
|---|---|
| `table4_v8_vs_v7.csv` | Table 4: mean over seeds of `over`, `t90`, `ipk_avg`, `Terr` (v8) next to the v7 manuscript values and the differences `d_*` |
| `table5_v8_vs_v7.csv` | Table 5: mean `over`, `t90` (v8) next to v7 |
| `table6_v8_vs_v7.csv` | Table 6 at the speeds of the manuscript table, v8 next to v7 (`div_v8` = divergent runs, `stall_v8` = mean stalled updates) |
| `table6_v8_all_speeds.csv` | Table 6 for all five speeds |
| `table7_v8_vs_v7.csv` | Table 7 with v7 values. Caution: in the `Tightened` row, V1 and V3 `Ipk` (131, 796 A) are seed-231 values; the manuscript and `regenerated/table7_v8.csv` use the mean over seeds (129, 795 A) |
| `regenerated/` | Output of `code/make_tables_v8.py` (v8 values only, with run counts) |

The v7 columns are the numbers of an earlier draft that used a two-update computation delay; they are kept only for comparison.
