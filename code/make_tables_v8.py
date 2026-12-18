"""Regenerate the v8 columns of Tables 4-7 from the stored raw results.

Usage: python make_tables_v8.py [RESULTS_DIR] [OUT_DIR]
  RESULTS_DIR defaults to ../results/v8 (holds v8_steps.csv, v8_vehicle_final.csv)
  OUT_DIR     defaults to RESULTS_DIR/regenerated

Tables 4-6: mean over the evaluation seeds 231-240 (up steps only).
Table 7: seeds 231-233 (V1: 231-232); see the comment at Table 7 for T_ov.
Divergent runs are kept in the raw files; the count is reported in the column `div`.
"""
import os
import sys

import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
RES = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "results", "v8")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(RES, "regenerated")
os.makedirs(OUT, exist_ok=True)

d = pd.read_csv(os.path.join(RES, "v8_steps.csv"))
up = d[d.Tb > d.Ta]

# Table 4: nominal 88 -> 220 N m up step, 3 kHz (tag T4), plus 2 and 5 kHz (tag T4f)
t4 = (up[up.tag.isin(["T4", "T4f"])]
      .groupby(["name", "f", "n"])
      .agg(over=("over", "mean"), t90=("t90", "mean"), ipk_avg=("ipk_avg", "mean"),
           Terr=("Terr", "mean"), div=("div", "sum"), runs=("seed", "size"))
      .reset_index())
t4.to_csv(os.path.join(OUT, "table4_v8.csv"), index=False, float_format="%.3f")

# Table 5: other speeds and step sizes (tag T5)
t5 = (up[up.tag == "T5"]
      .assign(step=lambda x: x.Ta.map("{:g}".format) + "-" + x.Tb.map("{:g}".format))
      .groupby(["n", "step", "name"])
      .agg(over=("over", "mean"), t90=("t90", "mean"), div=("div", "sum"), runs=("seed", "size"))
      .reset_index())
t5.to_csv(os.path.join(OUT, "table5_v8.csv"), index=False, float_format="%.3f")

# Table 6: plant/model mismatch cases (tag T6), all speeds
t6 = (up[up.tag == "T6"]
      .groupby(["name", "n", "case"])
      .agg(over=("over", "mean"), t90=("t90", "mean"), Terr=("Terr", "mean"),
           div=("div", "sum"), stall=("stall", "mean"), hold=("hold", "mean"), runs=("seed", "size"))
      .reset_index())
t6.to_csv(os.path.join(OUT, "table6_v8_all_speeds.csv"), index=False, float_format="%.3f")

# Table 7: vehicle scenarios. As in the manuscript caption: T_ov is taken from seed 231
# (the plotted trace); I_pk, T_e (RMS torque error) and the other columns are means over seeds.
v = pd.read_csv(os.path.join(RES, "v8_vehicle_final.csv"))
t7 = (v.groupby(["name", "scen"])
      .agg(Ipk=("Ipk", "mean"), Te_rms=("Terms", "mean"), busy_pct=("busy", "mean"),
           lam_pk_pct=("lam_pk", "mean"), v_rmse_kmh=("v_rmse_kmh", "mean"), t130=("t130", "mean"),
           div=("div", "sum"), runs=("seed", "size"))
      .reset_index())
tov = v[v.seed == 231][["name", "scen", "Tov"]].rename(columns={"Tov": "Tov_seed231"})
t7 = tov.merge(t7, on=["name", "scen"])
t7.to_csv(os.path.join(OUT, "table7_v8.csv"), index=False, float_format="%.3f")

print("written to", os.path.abspath(OUT))
