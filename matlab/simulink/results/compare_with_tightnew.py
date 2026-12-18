"""Rebuild simulink_vs_python_v8_tightnew.csv: Simulink results (compare_simulink_python.csv)
against the Python runs of results/v8/v8_steps.csv (seed 231, 3 kHz, up step, measured Tightened back-off).
Usage, from the repository root: python matlab/simulink/results/compare_with_tightnew.py"""
import pandas as pd
c = pd.read_csv("matlab/simulink/results/compare_simulink_python.csv")
st = pd.read_csv("results/v8/v8_steps.csv")
s = st[(st.tag == "T4") & (st.Ta == 88) & (st.f == 3) & (st.seed == 231)][["name", "n", "over", "t90", "ipk_avg", "Terr"]]
m = c[["name", "n", "over_sl", "t90_sl", "ipk_avg_sl", "Terr_sl"]].merge(s, on=["name", "n"])
m = m.rename(columns={"over": "over_py", "t90": "t90_py", "ipk_avg": "ipk_avg_py", "Terr": "Terr_py"})
for a, b in (("over", "d_over"), ("t90", "d_t90"), ("ipk_avg", "d_ipk"), ("Terr", "d_Terr")):
    m[b] = m[a + "_sl"] - m[a + "_py"]
m.to_csv("matlab/simulink/results/simulink_vs_python_v8_tightnew.csv", index=False)
print(m[["d_over", "d_t90", "d_ipk", "d_Terr"]].agg(["min", "max"]))
