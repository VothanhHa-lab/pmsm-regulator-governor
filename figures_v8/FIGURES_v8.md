# Simulation figures for the v9 manuscript (v8 reference model)

Model: Python rebuild (`../code`), **one-update computation delay and physical dead-time error** (user decision 2026-12-17, final), 3 kHz PWM, double update. Traces use seed 231; sweeps use the mean of seeds 231-240. Constrained MPC (Np = 4, λ = 1.0) and the speed-scheduled ramp (800/800/140/140/200 kA/s) were retuned on development seeds 1-3 for this model.
Style (group rule): Times-type serif (Nimbus Roman, metric clone of Times New Roman), 1.5 pt lines, light grid, legend, red / green / pure blue / black, series told apart by colour and by line style or marker. Each figure is given as PDF, SVG and PNG at 600 dpi.
These figures replace those in `../figures/` (v7 configuration, now superseded).

## Fig. A `fig_trace_v8` (two-column, 7.2 in)
Place: Section IV-B, right after Table 4.
Caption: Torque-step response (88 to 220 N m at t = 0.1 s, 3 kHz). (a)-(f) 8000 r/min: (a) electromagnetic torque, 1 ms centred moving average; (b) current magnitude averaged over one PWM period with I_max = 800 A; (c) d-axis and (d) q-axis current; (e) step fraction α* of the governor and slope fraction of the scheduled ramp; (f) unscaled regulator output |u|/V_b. (g), (h) torque and current magnitude at 1500 r/min.
Remark: without the governor the torque overshoots by 35.5 N m at 8000 r/min and |i| reaches 877 A, 10 % above I_max. The governor limits the overshoot to 3.6 N m and the peak to 775 A, at the cost of a rise time of 2.62 ms instead of 1.32 ms. At 1500 r/min the governor never acts (α* = 1) and all DCVR-based responses coincide.

## Fig. B `fig_dq_trajectory_v8` (one column, 3.5 in)
Place: Section IV-B, after Fig. A.
Caption: Current trajectories in the dq plane for the 8000 r/min step of Fig. A (1 ms before to 8 ms after the step). Dotted: current limit |i| = 800 A; dashed: steady-state voltage limit (resistance neglected); squares: initial and final operating points of the reference generator.
Remark: the DCVR trajectory leaves the current circle (877 A peak); the governed trajectories approach the final point from inside it.

## Fig. C `fig_speed_sweep_v8` (two-column)
Place: Section IV-B, summarising Table 4 over speed.
Caption: Step response versus speed at 3 kHz: (a) torque overshoot, (b) peak current averaged over one PWM period, (c) rise time t90. Markers: mean over ten noise seeds (231-240); bars: minimum to maximum.
Remark: the DCVR overshoot is largest at 6000 r/min (48.9 N m) and its peak exceeds I_max at 8000 and 10000 r/min (878 A and 856 A). The governor keeps the overshoot at or below 3.7 N m at every speed and the peak at 775 A at 8000 r/min; the price is a rise time of 2.97 ms at 6000 r/min and 2.63 ms at 8000 r/min. At 10000 r/min the governed peak is 835 A: above I_max but below the governor bound I_g = 1.05 I_max = 840 A, which the text must state. Constrained MPC reaches 848 A there. Seed spread: below 1 N m and 3 A everywhere.

## Fig. D `fig_trade_v8` (two-column)
Place: Section IV-C (comparison) and IV-D (robustness).
Caption: (a), (b) Rise time versus overshoot of the twelve controllers at 1500 and 8000 r/min (3 kHz, mean of ten seeds). (c) Overshoot at 8000 r/min when the plant differs from the model used by the controllers (cases of Table 6).
Remark: at 1500 r/min eight DCVR-based methods give the same point (1.36 ms, 0.92 N m) because no constraint is active; they overlap in panel (a). At 8000 r/min the governors, the 120 kA/s ramp and the scheduled ramp form a cluster at 2.6-2.9 ms and 3.3-3.7 N m, while the anti-windup schemes stay at 24-39 N m. Under plant mismatch the governor stays at or below 3.6 N m in all thirteen cases; constrained MPC reaches 10.8 N m (L −30 %) and 20.9 N m (I_s = 800 A), and the O∞ governor 20.2 N m (V_dc −15 %).

## Fig. E `fig_vehicle_v8` (two-column)
Place: Section IV-E, with Table 7.
Caption: Vehicle scenarios for seed 231 (3 kHz). (a) Vehicle speed and (d) current magnitude (100 ms moving average) in the urban scenario V1; (b), (c) torque, 1 ms centred moving average, and (e), (f) current magnitude averaged over one PWM period, in the uphill (V2) and wet-road (V3) scenarios around the full-torque demand at 0.5 s. Grey: reference; dotted: 800 A.
Remark: in V1 the governor never acts and all four traces coincide. At the full-torque demand DCVR overshoots to 343 N m in V2 and 672 N m in V3 (1 ms average), with period-averaged current peaks of 1011 A and 1268 A; the governor keeps 784 A and 796 A, and the constrained MPC 810 A and 799 A. The speed-scheduled ramp, tuned on torque steps at constant speed, reaches 945 A in V3. Driver, tyre and traction-control models are assumptions of the rebuild.

## Fig. F `fig_param_overshoot` (two-column, manuscript v19 Fig. 9)
Script: `code/plot_param_overshoot.py` (reads `results/v8/v8_steps.csv` tags T4 and T6 and `results/v8/table6_v8_all_speeds.csv`; no new simulation). Data: `results/v8/param_overshoot_data.csv`.
Place: Section IV-I (parameter error), after Table 7.
Caption: Torque overshoot of the main step against parameter error at 3 kHz, (a)-(c) 6000 r/min and (d)-(f) 8000 r/min, mean of seeds 231-240, log scale. Deviation 0 is the nominal step; inductance cases change L_d and L_q together. Open markers: mean steady torque error above 10 %.
Remark: R_s +50 % changes little (governor 2.4 N m). At 6000 r/min the governor rises to 5.1 and 7.5 N m with both inductances 20 % and 30 % low, and to 32.6 N m with psi_f +5 % (Assumption 2 violated). DCVR alone spans 2.0-52.3 N m over these cases. The O-inf governor's 2.1-2.2 N m at 8000 r/min with L low or psi_f high comes with steady torque errors of 59-64 %.
