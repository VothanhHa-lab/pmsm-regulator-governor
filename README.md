# Closed-form reference governor for discrete-domain PMSM current regulators — code and data

This repository accompanies the manuscript

> T. H. Vo, Q. V. Vo and G. M. T. Nguyen, "Closed-Form Reference Governor for Discrete-Domain PMSM Current Regulators: Exact Loop Reduction and Recursive Feasibility in Field Weakening," submitted to *IEEE Access*.

All results are from simulation. No hardware-in-the-loop, processor-in-the-loop or bench test has been carried out.

The stored results were produced with the **v8 reference model**: one-update computation delay (the duty cycles computed from the sample at update *k* are applied over [(k+1)T_s, (k+2)T_s)), physical dead-time error −sign(i)·V_dc·t_d/T_pwm, 3 kHz PWM with double update. Earlier drafts (v7) used a two-update delay; those numbers are not reproduced by this version of the code and are shown only as reference columns in the `*_vs_v7.csv` tables.

## Contents

| Path | Content |
|---|---|
| `code/params.py` | Motor, inverter and controller parameters (Table 2), plant mismatch cases of Table 6, tuned constants |
| `code/plant.py`, `code/simulate.py` | Switching-inverter IPMSM plant (two-level inverter, dead time, computation delay, optional magnetic saturation, measurement noise) and simulation loop; step-test metrics of Section IV-B (`step_metrics`) |
| `code/controllers.py` | Discrete-domain voltage regulator (DCVR), proposed N-step governor, one-step governor, tightened governor, conditioning and d-axis-priority anti-windup, fixed and speed-scheduled ramps, complex-vector PI (CVPI) |
| `code/mpc.py`, `code/oinf.py` | Constrained MPC baseline and O∞ reference-governor baseline (maximal output admissible sets) |
| `code/vehicle.py` | Road-load, driver, tyre and traction-control models and the vehicle scenarios V1–V3 |
| `code/experiments.py` | Controller factory and the torque-step job used by all step tests |
| `code/v8_stage1.py` | O∞ set bank and tuning of the MPC and the scheduled ramp on development seeds 1–3 |
| `code/v8_stage2.py` | Step tests of Tables 4, 5 and 6 on evaluation seeds 231–240 |
| `code/v8_vehicle.py` | Vehicle scenarios of Table 7 |
| `code/v8_tight_rerun.py` | Re-run of the tightened governor with the measured back-off (0.91 V, 4.53 A) |
| `code/make_tables_v8.py` | Regenerates Tables 4–7 from the stored raw results (seconds) |
| `code/timing_v8.py` | Host execution time per update of each controller (Table 9) |
| `code/theory_check.py` | Numerical checks of Lemma 1, the tail index N* and Theorem 1 (functions; see below) |
| `code/robust_check.py` | Numerical check of Lemma 2, Corollary 1 and Theorem 2 (robust extension) on the reduced averaged model |
| `code/eval_main.py` | Earlier grid driver (v7 timing study); not used for the reported numbers |
| `results/v8/` | Raw results of every run, including divergent runs, and the aggregated tables; see `DATA_DICTIONARY.md` |
| `results/v8/regenerated/` | Output of `make_tables_v8.py` |
| `figures_v8/` | Figures of the manuscript (PDF, SVG, PNG 600 dpi) and `FIGURES_v8.md` with captions |
| `matlab/` | MATLAB port of the simulation and a script-built Simulink block-diagram model (see "MATLAB and Simulink" below) |
| `RESEARCH_LOG.md` | Chronological log of the rebuild: decisions, runs, checks and open points |
| `DATA_DICTIONARY.md` | Column definitions and units of every result file |

## Requirements

Python 3.13 with the package versions in `requirements.txt` (numpy 2.5.3, scipy 1.18.1, pandas 3.0.5, matplotlib 3.11.2). Tested on Linux. The simulations use only the standard library `multiprocessing` for parallel runs.

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
```

## Reproducing the tables

### Level 1 — from the stored raw results (seconds)

```bash
python3 code/make_tables_v8.py            # reads results/v8/, writes results/v8/regenerated/
```

| Manuscript item | Raw data | Output of `make_tables_v8.py` | Selection |
|---|---|---|---|
| Table 4 (nominal step 88→220 N·m, five speeds; 3 kHz, plus 2 and 5 kHz) | `v8_steps.csv`, `tag` = `T4`, `T4f` | `table4_v8.csv` | up steps, mean over seeds 231–240 |
| Table 5 (other speeds and step sizes) | `v8_steps.csv`, `tag` = `T5` | `table5_v8.csv` | up steps, mean over seeds |
| Table 6 (parameter errors, saturation, V_dc −15 %) | `v8_steps.csv`, `tag` = `T6` | `table6_v8_all_speeds.csv` | up steps, mean over seeds, per speed |
| Table 7 (vehicle scenarios V1–V3) | `v8_vehicle_final.csv` | `table7_v8.csv` | T_ov from seed 231; I_pk, T_e and the other columns mean over seeds 231–233 (V1: 231–232) |

The regenerated Tables 4–6 agree to the last stored digit with `table4_v8_vs_v7.csv`, `table5_v8_vs_v7.csv` and `table6_v8_all_speeds.csv` (85, 40 and 351 rows). The regenerated Table 7 agrees with Table 7 of the manuscript after rounding.

### Level 2 — re-running the simulations

```bash
cd code
python3 v8_stage1.py ../run              # O∞ bank (46 speeds, about 7 min) + tuning on seeds 1–3
                                         #   -> ../run/oinf_bank_3kHz.pkl, dev_tuning.csv, v8_tuning.json
python3 v8_stage2.py ../run              # Tables 4–6, 4920 step runs  -> ../run/v8_steps.csv
python3 v8_vehicle.py ../run             # Table 7, 56 runs            -> ../run/v8_vehicle.csv, v8_vehicle_traces.pkl
python3 v8_tight_rerun.py ../run         # tightened governor, measured back-off -> ../run/tight_steps.csv, tight_vehicle.csv
python3 make_tables_v8.py <RESULTS_DIR> <OUT_DIR>
```

Notes:

- `v8_stage2.py` and `v8_vehicle.py` run the tightened governor with the back-off set in `params.py` (`TV_TIGHT`, `TI_TIGHT`). The stored `v8_steps.csv` and `v8_vehicle_final.csv` were assembled by merging the output of `v8_tight_rerun.py` into the stage-2 and vehicle files: rows with the measured back-off are named `Tightened`, rows with the earlier back-off (8.2 V, 24 A) are named `Tightened (v7 back-off)`. The merge was done interactively; no script for it is included.
- Recorded run times: O∞ bank 432 s; one step run 0.2 s (DCVR or proposed governor, one core); vehicle runs 1.6 CPU-hours in total (V1 about 280 s per run); tightened re-run 3 min on four cores. The MPC and O∞ step runs are slower.
- Check of determinism: re-running seed 231 at 8000 r/min, 3 kHz gives exactly the stored values (DCVR: overshoot 35.5164 N·m, t90 1.3205 ms, peak 877.3612 A; proposed governor: 3.5813 N·m, 2.6154 ms, 775.0213 A).
- `theory_check.py` contains the functions `tail_index`, `nominal_step` and `random_steps`; it has no command-line entry. Each row of `random_steps` is (max |v|/V_b, max |i|/I_g, reference reached, number of scaled updates). Example: `python3 -c "import params as P, theory_check as tc; print(tc.random_steps(P.motor_at(3000), n_runs=5))"` from `code/`.
- `robust_check.py` is self-contained (numpy only): `python3 robust_check.py`.

## Execution time (Table 9)

```bash
python3 code/timing_v8.py                # writes results/v8/python_timing_v8.csv (about 1 min)
```

The script times `control()` of DCVR, the one-step governor, the proposed governor, the O∞ governor and the constrained MPC with `time.perf_counter_ns` during one step run (3 kHz, 8000 r/min, seed 231, 88→220 N·m), drops the first 200 of 1200 calls and reports the median and 99th percentile in µs. The times are host-dependent: a re-run on another x86-64 Linux machine gave medians 5.4, 8.2, 45.0, 35.6 and 35.0 µs against the stored 5.8, 9.0, 53.5, 42.1 and 44.3 µs; the overshoot column, a check that the timed run is the reported one, was identical. The stored file has a `setup` column with the test conditions where the script writes `oinf_rows` (2432 rows of the O∞ set at 8000 r/min).

## Figures

The figures in `figures_v8/` were drawn from the runs above; captions and the values quoted in the text are in `figures_v8/FIGURES_v8.md`. **The plotting scripts are not yet in this repository**, and the time traces they need (seed 231) are not stored: `v8_vehicle.py` writes the vehicle traces to `v8_vehicle_traces.pkl`, and the step-test traces are produced with `step_job(..., trace=True)` in `experiments.py`.

## MATLAB and Simulink

`matlab/` contains a MATLAB port of the simulation (`init_parameters.m`, `run_simulation.m`, `proposed_controller.m`, `baseline_controller.m`, `performance_metrics.m`, `plot_results.m`; see `matlab/README_MATLAB.md`) and, in `matlab/simulink/`, a script that builds a Simulink model laid out as the control structure of the manuscript (inverse Park, SVPWM with computation delay, inverter with dead time, PMSM, Clarke and Park transforms, governor, regulator); see `matlab/simulink/README_SIMULINK.md`.

**Status: the Simulink model has been generated by script but has not yet been opened, compiled or simulated in Simulink.** The block functions and the timing were checked only with an Octave emulation of the same diagram (`sl_blockcheck.m`). With 32 sub-steps per log sample at 8000 r/min, seed 231, the emulation gives DCVR 35.73 N·m / 1.308 ms / 879.0 A and the proposed governor 3.66 N·m / 2.590 ms / 775.4 A, against Python 35.52 / 1.32 / 877.4 and 3.58 / 2.62 / 775.0. The reference values for a Simulink comparison are in `matlab/simulink/expected_python_v8.csv`; `sl_compare.m` writes the comparison. The measurement-noise sequences used by Python are in `matlab/simulink/noise/`. Constrained MPC, the O∞ governor, the saturation cases and the vehicle scenarios exist only in Python.

The MATLAB port (`run_simulation.m`) was checked in Octave (8.4 and 11.3) against Python; it was not run in MATLAB.

## Parameters

The motor parameters are equivalent values derived from published ratings of a rear-wheel-drive electric car. They are not measurements of a production motor, and the manufacturer has not been involved in this work. Driver, tyre and traction-control models of the vehicle scenarios are assumptions of this study.

## Licenses

- Code: MIT License (`LICENSE`).
- Data in `results/` and figures in `figures_v8/`: Creative Commons Attribution 4.0 International (`LICENSE-DATA`).

## Citation

Please cite the article and this repository; see `CITATION.cff`.

## Contact

Thanh Ha Vo, University of Transport and Communications, Hanoi, Vietnam — vothanhha.ktd@utc.edu.vn
