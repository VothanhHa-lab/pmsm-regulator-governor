"""Fig. 9 of the IEEE Access manuscript (v19): torque overshoot against parameter error.

Reads only archived v8 results (no new simulation):
  results/v8/v8_steps.csv            tag T4 (nominal main step) and T6 (Table 7 robustness runs)
  results/v8/table6_v8_all_speeds.csv  per-case means over seeds 231-240

Usage:  python plot_param_overshoot.py [results_dir] [out_dir]
Defaults: ../results/v8 and ../figures_v8 relative to this file.
Writes fig_param_overshoot.{pdf,svg,png} (PNG at 600 dpi) and param_overshoot_data.csv.
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent
RES = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "results" / "v8"
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parent / "figures_v8"
OUT.mkdir(parents=True, exist_ok=True)

# Group figure rules: Times New Roman, faint grid, 1.5 pt lines, red/green/blue/black + line styles
plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "Times"],
    "mathtext.fontset": "stix", "font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 8, "legend.frameon": False,
    "lines.linewidth": 1.5, "grid.alpha": 0.35, "grid.linewidth": 0.5,
    "xtick.direction": "out", "ytick.direction": "out",
    "pdf.fonttype": 42, "ps.fonttype": 42, "savefig.bbox": "tight",
})

CTRL = [("Proposed", "Proposed governor", "#E00000", "-", "o"),
        ("DCVR", "DCVR alone", "black", "--", "s"),
        ("O-inf governor", r"$O_\infty$ governor", "#0000FF", "-.", "^"),
        ("Constrained MPC", "Constrained MPC", "#009000", ":", "D")]
ZO = {"Proposed": 6, "DCVR": 3, "O-inf governor": 4, "Constrained MPC": 5}
GROUPS = [("Stator resistance $R_s$", [(0, None), (50, "Rs+50%")]),
          ("Inductances $L_d$, $L_q$", [(-30, "L-30%"), (-20, "L-20%"), (0, None), (20, "L+20%")]),
          (r"PM flux linkage $\psi_f$", [(-15, "psi-15%"), (-10, "psi-10%"), (0, None), (5, "psi+5%")])]
SPEEDS = [6000, 8000]
# value labels: (row, col, controller, deviation, text x, text y)
LBL = [(0, 0, "DCVR", 0, 8, 30), (0, 1, "DCVR", -20, -10, 25), (0, 1, "Proposed", -30, -26, 14),
       (0, 2, "DCVR", 5, 6.0, 85), (0, 2, "Proposed", 5, 6.0, 18),
       (1, 0, "DCVR", 0, 8, 20), (1, 1, "Constrained MPC", -30, -26, 20),
       (1, 2, "Constrained MPC", -10, -14.5, 16)]

steps = pd.read_csv(RES / "v8_steps.csv")
t6 = pd.read_csv(RES / "table6_v8_all_speeds.csv").set_index(["name", "n", "case"])
seeds = steps.loc[steps.tag == "T6", "seed"].unique()
nom = (steps[(steps.tag == "T4") & (steps.f == 3) & (steps.Ta == 88) & (steps.Tb == 220)
             & steps.seed.isin(seeds)].groupby(["name", "n"])[["over", "Terr"]].mean())


def val(name, n, case):
    r = nom.loc[(name, n)] if case is None else t6.loc[(name, n, case)]
    return float(r["over"]), float(r["Terr"])


rows = []
fig, axs = plt.subplots(2, 3, figsize=(7.2, 4.9), sharey=True,
                        gridspec_kw=dict(wspace=0.06, hspace=0.30))
for i, n in enumerate(SPEEDS):
    for j, (title, pts) in enumerate(GROUPS):
        ax = axs[i, j]
        xs = [p for p, _ in pts]
        span = max(xs) - min(xs)
        for key, lab, c, ls, mk in CTRL:
            v = [val(key, n, cs) for _, cs in pts]
            ys = [a for a, _ in v]
            ax.plot(xs, ys, color=c, ls=ls, lw=1.5, zorder=ZO[key])
            for (p, cs), (a, e) in zip(pts, v):
                ax.plot(p, a, marker=mk, ms=4.5, color=c, mfc="white" if e > 10 else c,
                        mew=1.0, ls="none", zorder=ZO[key] + 0.5)
                rows.append(dict(speed_rpm=n, parameter=title.split(" $")[0], deviation_pct=p,
                                 case=cs or "Nominal", controller=key,
                                 overshoot_Nm=round(a, 3), steady_torque_error_pct=round(e, 3)))
        cmap = {k: c for k, _, c, _, _ in CTRL}
        for r, cc, key, dev, tx, ty in LBL:
            if (r, cc) != (i, j):
                continue
            y = val(key, n, dict(pts)[dev])[0]
            ax.annotate(f"{y:.1f}", xy=(dev, y), xytext=(tx, ty), fontsize=7, color=cmap[key],
                        ha="center" if (i, j, key) == (1, 2, "Constrained MPC") else "left", va="center",
                        arrowprops=dict(arrowstyle="-", lw=0.6, color=cmap[key], shrinkA=1, shrinkB=3),
                        zorder=8)
        ax.set_yscale("log")
        ax.set_ylim(0.4, 130)
        ax.set_yticks([0.5, 1, 2, 5, 10, 20, 50, 100])
        ax.set_yticklabels(["0.5", "1", "2", "5", "10", "20", "50", "100"])
        ax.minorticks_off()
        ax.set_xticks(xs)
        ax.set_xticklabels([f"+{x}" if x > 0 else f"{x}" for x in xs])
        ax.set_xlim(min(xs) - 0.14 * span, max(xs) + (0.30 if j == 2 else 0.14) * span)
        ax.grid(True)
        if i == 0:
            ax.set_title(title)
        if i == 1:
            ax.set_xlabel("Parameter deviation (%)")
        if j == 0:
            ax.set_ylabel(f"Torque overshoot (N$\\,$m)\n{n} r/min")
        ax.text(-0.30 if j == 0 else -0.08, 1.03, "abcdef"[3 * i + j], transform=ax.transAxes,
                fontsize=10, fontweight="bold", ha="left", va="bottom")

handles = [plt.Line2D([], [], color=c, ls=ls, lw=1.5, marker=mk, ms=4.5) for _, _, c, ls, mk in CTRL]
handles.append(plt.Line2D([], [], color="0.3", ls="none", marker="o", mfc="white", ms=4.5))
fig.legend(handles, [l for _, l, _, _, _ in CTRL] + ["steady torque error > 10 %"],
           loc="upper center", ncol=5, bbox_to_anchor=(0.5, 1.0), columnspacing=1.2, handlelength=2.6)
fig.subplots_adjust(top=0.86)
for ext in ("pdf", "svg"):
    fig.savefig(OUT / f"fig_param_overshoot.{ext}")
fig.savefig(OUT / "fig_param_overshoot.png", dpi=600)
plt.close(fig)
pd.DataFrame(rows).to_csv(OUT / "param_overshoot_data.csv", index=False)
print("written to", OUT)
