"""Result figures of the IEEE Access manuscript (v20), drawn in one common style.

Common style (group rule R2026-UTC-10 and the author's requests of 2026-12-18):
  Times New Roman, all text black, 1.5 pt data lines, faint grid,
  series told apart by colour (red, green, blue, black, grey) and line style or marker,
  legends, panel letters, operating conditions and value labels inside the axes,
  value labels with thin black leader lines. PDF + SVG + PNG (600 dpi).

Inputs (no new simulation for Figs. 7-9):
  results/v8/v8_steps.csv, results/v8/table6_v8_all_speeds.csv
  traces pickle made by make_traces_v20.py (seed 231 re-runs of the v8 model) for Figs. 3, 5, 6, 10

Usage: python plot_figures_v20.py TRACES.pkl [results_dir] [out_dir]
"""
import pickle
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

HERE = Path(__file__).resolve().parent

plt.rcParams.update({
    "font.family": "serif", "font.serif": ["Times New Roman", "Liberation Serif", "Times"],
    "mathtext.fontset": "stix", "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
    "xtick.labelsize": 7, "ytick.labelsize": 7, "legend.fontsize": 7,
    "text.color": "black", "axes.labelcolor": "black", "xtick.color": "black", "ytick.color": "black",
    "axes.edgecolor": "black", "axes.linewidth": 0.6, "lines.linewidth": 1.5,
    "axes.grid": True, "grid.color": "0.85", "grid.linewidth": 0.5,
    "legend.frameon": True, "legend.framealpha": 0.9, "legend.edgecolor": "0.6", "legend.fancybox": False,
    "legend.borderpad": 0.35, "legend.handlelength": 2.6, "legend.labelspacing": 0.25,
    "xtick.direction": "in", "ytick.direction": "in", "xtick.top": True, "ytick.right": True,
    "pdf.fonttype": 42, "ps.fonttype": 42, "svg.fonttype": "path", "savefig.bbox": "tight",
    "savefig.pad_inches": 0.02,
})

# one colour / line style per controller, used in every figure
STY = {
    "DCVR": dict(color="#E00000", ls="-", marker="o", label="DCVR (no governor)"),
    "Proposed": dict(color="#008000", ls="--", marker="s", label="Proposed governor ($N$ = 11)"),
    "Scheduled ramp": dict(color="#0000FF", ls="-.", marker="^", label="Speed-scheduled ramp"),
    "Constrained MPC": dict(color="black", ls=":", marker="D", label="Constrained MPC"),
    "O-inf governor": dict(color="0.5", ls=(0, (5, 1, 1, 1, 1, 1)), marker="P", label=r"$O_\infty$ governor"),
}
REFC = "0.45"   # reference / limit lines
TRACE_NAMES = ["DCVR", "Proposed", "Scheduled ramp", "Constrained MPC"]


def tag(ax, letter, text="", loc="upper left"):
    """Panel letter and operating condition, inside the axes."""
    x, ha = (0.025, "left") if "left" in loc else (0.975, "right")
    y, va = (0.965, "top") if "upper" in loc else (0.035, "bottom")
    s = f"({letter})" + (f" {text}" if text else "")
    ax.text(x, y, s, transform=ax.transAxes, ha=ha, va=va, fontsize=8, zorder=20,
            bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.0))


def note(ax, s, xy, xytext, ha="left", va="center", coords="data"):
    """Value label in black with a thin black leader line."""
    ax.annotate(s, xy=xy, xytext=xytext, textcoords=coords, fontsize=7, color="black", ha=ha, va=va, zorder=21,
                arrowprops=dict(arrowstyle="-", lw=0.5, color="black", shrinkA=0.5, shrinkB=1.5),
                bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.3))


def text_in(ax, s, x, y, ha="left", va="center", coords="axes"):
    tr = ax.transAxes if coords == "axes" else ax.transData
    ax.text(x, y, s, transform=tr, fontsize=7, ha=ha, va=va, zorder=21,
            bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.3))


def line(ax, x, y, name, **kw):
    s = STY[name]
    ax.plot(x, y, color=s["color"], ls=s["ls"], lw=kw.pop("lw", 1.5), label=s["label"], **kw)


def movavg(x, n):
    n = max(1, int(n))
    if n == 1:
        return np.asarray(x, float)
    k = np.ones(n) / n
    return np.convolve(x, k, mode="same")


def save(fig, out, name):
    out.mkdir(parents=True, exist_ok=True)
    for ext in ("pdf", "svg"):
        fig.savefig(out / f"{name}.{ext}")
    fig.savefig(out / f"{name}.png", dpi=600)
    plt.close(fig)


# ---------------------------------------------------------------- data access
def load_steps(res):
    d = pd.read_csv(res / "v8_steps.csv")
    main = d[(d.tag == "T4") & (d.f == 3) & (d.Ta == 88) & (d.Tb == 220) & d.seed.between(231, 240)]
    return d, main


def step_trace(tr, name, n):
    row, r = tr[("step", name, n)]
    t = r["t"] - 0.1
    nr = r["n_rec"]
    Ts = r["Ts"]
    Tf = movavg(r["Te"], round(1e-3 / (Ts / nr)))            # 1 ms centred moving average
    pwm = 2 * nr                                               # one PWM period = two updates
    imag = movavg(np.hypot(r["id"], r["iq"]), pwm)
    idf, iqf = movavg(r["id"], pwm), movavg(r["iq"], pwm)
    tc = r["t_ctrl"] - 0.1
    return row, t, Tf, imag, idf, iqf, tc, r.get("ctrl")


# ---------------------------------------------------------------- Fig. 3 design study
def fig_design(tr, out):
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.35), gridspec_kw=dict(wspace=0.30))
    ax = axs[0]
    styles = [("#E00000", "--"), ("#008000", "-"), ("#0000FF", "-.")]
    for (kz, (c, ls)) in zip((0.15, 0.25, 0.5), styles):
        K = 21
        i = np.zeros(K + 2)
        for k in range(K):
            i[k + 2] = i[k + 1] + kz * (1.0 - i[k])          # reduced loop, unit step at k = 0
        ax.step(np.arange(K + 2), i, where="post", color=c, ls=ls, label=rf"$k_z$ = {kz}")
    ax.set_xlim(0, 20)
    ax.set_ylim(0, 1.45)
    ax.set_xlabel("Update $k$")
    ax.set_ylabel("Current response (p.u.)")
    tag(ax, "a", r"loop $k_z/(z(z-1))$, unit step")
    ax.legend(loc="lower right")

    for ax, keys, labs, n, letter in (
            (axs[1], ("VgA", "VgB", "VgC"), (r"$V_g$ = 0.97$V_b$", r"$V_g$ = 1.0$V_b$", r"$V_g$ = 1.1$V_b$"), 8000, "b"),
            (axs[2], ("KzA", "KzB", "KzC"), (r"$k_z$ = 0.15", r"$k_z$ = 0.25", r"$k_z$ = 0.5"), 1500, "c")):
        for key, lab, (c, ls) in zip(keys, labs, styles):
            row, r = tr[("design", key)]
            t = (r["t"] - 0.1) * 1e3
            Tf = movavg(r["Te"], round(1e-3 / (r["Ts"] / r["n_rec"])))
            m = (t > -2) & (t < 12)
            ax.plot(t[m], Tf[m], color=c, ls=ls, label=lab)
        ax.set_xlim(-2, 12)
        ax.set_ylim(70, 275)
        ax.set_xlabel("Time after step (ms)")
        ax.set_ylabel("Torque (N m)")
        ax.legend(loc="lower right")
    tag(axs[1], "b", "8000 r/min,\none-step governor")
    tag(axs[2], "c", "1500 r/min,\nDCVR")
    save(fig, out, "fig_design_v8")


# ---------------------------------------------------------------- Fig. 5 step traces
def fig_trace(tr, out, Vb):
    fig, axs = plt.subplots(4, 2, figsize=(7.2, 8.4), gridspec_kw=dict(hspace=0.32, wspace=0.26))
    W = (-1.0, 8.0)
    data = {nm: step_trace(tr, nm, 8000) for nm in TRACE_NAMES}
    low = {nm: step_trace(tr, nm, 1500) for nm in TRACE_NAMES}
    row = data["Proposed"][0]

    def win(t):
        return (t * 1e3 >= W[0]) & (t * 1e3 <= W[1])

    for nm in TRACE_NAMES:
        _, t, Tf, im, idf, iqf, tc, cl = data[nm]
        m = win(t)
        tm = t[m] * 1e3
        line(axs[0, 0], tm, Tf[m], nm)
        line(axs[0, 1], tm, im[m], nm)
        line(axs[1, 0], tm, idf[m], nm)
        line(axs[1, 1], tm, iqf[m], nm)
        mc = win(tc)
        if nm in ("Proposed", "Scheduled ramp"):
            line(axs[2, 0], tc[mc] * 1e3, cl["alpha"][mc], nm, drawstyle="steps-post")
        line(axs[2, 1], tc[mc] * 1e3, cl["vmag"][mc] / Vb, nm)
        _, t2, Tf2, im2, *_ = low[nm]
        m2 = win(t2)
        line(axs[3, 0], t2[m2] * 1e3, Tf2[m2], nm)
        line(axs[3, 1], t2[m2] * 1e3, im2[m2], nm)

    Tref = 220.0
    axs[0, 0].axhline(Tref, color=REFC, ls="--", lw=0.8)
    axs[0, 1].axhline(800, color=REFC, ls="--", lw=0.8)
    axs[1, 0].axhline(row["idr_end"], color=REFC, ls="--", lw=0.8)
    axs[1, 1].axhline(row["iqr_end"], color=REFC, ls="--", lw=0.8)
    axs[2, 1].axhline(1.0, color=REFC, ls="--", lw=0.8)

    def pk(nm, idx, fn=np.max):
        _, t, Tf, im, idf, iqf, *_ = data[nm]
        m = win(t) & (t > 0)
        arr = (Tf, im, idf, iqf)[idx][m]
        k = np.argmax(arr) if fn is np.max else np.argmin(arr)
        return t[m][k] * 1e3, arr[k]

    x, y = pk("DCVR", 0); note(axs[0, 0], f"DCVR {y:.0f} N m", (x, y), (x + 1.2, y + 12))
    x, y = pk("Proposed", 0); note(axs[0, 0], f"governor peak {y:.0f} N m", (x, y), (4.4, 160))
    x, y = pk("Constrained MPC", 0); note(axs[0, 0], f"MPC {y:.0f} N m", (x, y), (4.4, 120))
    text_in(axs[0, 0], r"$T^*$ = 220 N m", -0.85, Tref + 10, coords="data")
    x, y = pk("DCVR", 1); note(axs[0, 1], f"DCVR {y:.0f} A", (x, y), (x + 1.2, y + 25))
    x, y = pk("Proposed", 1); note(axs[0, 1], f"governor {y:.0f} A", (x, y), (5.2, 560))
    x, y = pk("Constrained MPC", 1); note(axs[0, 1], f"MPC {y:.0f} A", (x, y), (2.6, 610))
    text_in(axs[0, 1], r"$I_{\max}$ = 800 A", -0.85, 818, coords="data")
    x, y = pk("DCVR", 2, np.min); note(axs[1, 0], f"DCVR min {y:.0f} A", (x, y), (3.0, -835))
    x, y = pk("Proposed", 2, np.min); note(axs[1, 0], f"governor min {y:.0f} A", (x, y), (3.8, -545))
    text_in(axs[1, 0], rf"$i_d^*$ = {row['idr_end']:.0f} A", -0.85, row["idr_end"] + 18, coords="data")
    x, y = pk("DCVR", 3); note(axs[1, 1], f"DCVR max {y:.0f} A", (x, y), (3.4, 368))
    x, y = pk("Proposed", 3); note(axs[1, 1], f"governor max {y:.0f} A", (x, y), (4.4, 185))
    text_in(axs[1, 1], rf"$i_q^*$ = {row['iqr_end']:.0f} A", -0.85, row["iqr_end"] + 14, coords="data")
    # step fraction below one
    _, _, _, _, _, _, tc, cl = data["Proposed"]
    held = tc[(cl["alpha"] < 1.0) & (tc >= 0)]
    if held.size:
        dur = (held[-1] - held[0]) * 1e3 + (tc[1] - tc[0]) * 1e3
        note(axs[2, 0], rf"$\alpha^* < 1$ for {dur:.1f} ms", (held[0] * 1e3 + dur / 2, 0.45),
             (held[0] * 1e3 + dur + 1.5, 0.45))
    _, _, _, _, _, _, tc, cl = data["DCVR"]
    m = (tc >= 0) & (tc < 0.008)
    k = np.argmax(cl["vmag"][m])
    note(axs[2, 1], rf"DCVR max {cl['vmag'][m][k] / Vb:.2f} $V_b$", (tc[m][k] * 1e3, cl["vmag"][m][k] / Vb),
         (tc[m][k] * 1e3 + 1.6, cl["vmag"][m][k] / Vb + 0.01))
    text_in(axs[2, 1], r"$V_b$", 7.3, 1.012, coords="data")

    axs[3, 0].axhline(Tref, color=REFC, ls="--", lw=0.8)
    text_in(axs[3, 1], "DCVR, governor and ramp coincide\n(governor inactive)", 0.97, 0.3, ha="right")
    axs[3, 0].legend(loc="lower right", fontsize=7)

    labels = [("a", "8000 r/min", "Torque (N m)"), ("b", "8000 r/min", r"Current magnitude $\|\mathbf{i}\|$ (A)"),
              ("c", "8000 r/min", r"$d$-axis current $i_d$ (A)"), ("d", "8000 r/min", r"$q$-axis current $i_q$ (A)"),
              ("e", "8000 r/min", r"Step fraction $\alpha^*$ (-)"), ("f", "8000 r/min", r"Unscaled voltage $\|\mathbf{u}\|/V_b$ (-)"),
              ("g", "1500 r/min", "Torque (N m)"), ("h", "1500 r/min", r"Current magnitude $\|\mathbf{i}\|$ (A)")]
    for ax, (L, cond, yl) in zip(axs.flat, labels):
        ax.set_xlim(*W)
        ax.set_ylabel(yl)
        tag(ax, L, cond, loc="upper right" if L == "c" else "upper left")
    for ax in axs[3]:
        ax.set_xlabel("Time after torque step (ms)")
    axs[0, 0].set_ylim(70, 280)
    axs[0, 1].set_ylim(430, 960)
    axs[2, 0].set_ylim(-0.05, 1.2)
    axs[1, 0].set_ylim(-860, -440)
    axs[1, 1].set_ylim(110, 390)
    axs[3, 0].set_ylim(70, 240)
    save(fig, out, "fig_trace_v8")
    return data


# ---------------------------------------------------------------- Fig. 6 dq trajectory
def fig_dq(tr, out, motor):
    fig, ax = plt.subplots(figsize=(3.5, 3.4))
    data = {nm: step_trace(tr, nm, 8000) for nm in TRACE_NAMES}
    for nm in TRACE_NAMES:
        _, t, _, im, idf, iqf, *_ = data[nm]
        m = (t >= -1e-3) & (t <= 8e-3)
        line(ax, idf[m], iqf[m], nm, lw=1.2)
    th = np.linspace(0, np.pi, 400)
    ax.plot(800 * np.cos(th), 800 * np.sin(th), color=REFC, ls=":", lw=0.9)
    # steady voltage limit, resistance neglected
    we = motor["p"] * 8000 * np.pi / 30
    rv = motor["Vb"] / we
    x = np.linspace(-1000, 0, 800)
    y2 = (rv / motor["Lq"]) ** 2 - ((x * motor["Ld"] + motor["psi"]) / motor["Lq"]) ** 2
    ok = y2 >= 0
    ax.plot(x[ok], np.sqrt(y2[ok]), color=REFC, ls="--", lw=0.9)
    row = data["Proposed"][0]
    _, t, *_ = data["Proposed"]
    ida = data["Proposed"][4][np.searchsorted(t, -1e-3)]
    iqa = data["Proposed"][5][np.searchsorted(t, -1e-3)]
    ax.plot([row["idr_end"], ida], [row["iqr_end"], iqa], "ks", ms=4, mfc="white", zorder=10)
    note(ax, f"final ({row['idr_end']:.0f}, {row['iqr_end']:.0f}) A", (row["idr_end"], row["iqr_end"]), (-990, 560))
    note(ax, f"initial ({ida:.0f}, {iqa:.0f}) A", (ida, iqa), (-340, 215))
    k = np.argmax(data["DCVR"][3][(data["DCVR"][1] >= 0) & (data["DCVR"][1] <= 8e-3)])
    mm = (data["DCVR"][1] >= 0) & (data["DCVR"][1] <= 8e-3)
    note(ax, rf"DCVR max $\|\mathbf{{i}}\|$ = {data['DCVR'][3][mm][k]:.0f} A",
         (data["DCVR"][4][mm][k], data["DCVR"][5][mm][k]), (-990, 490))
    for nm, xyt, s in (("Proposed", (-340, 140), "governor"), ("Constrained MPC", (-990, 70), "MPC")):
        mm = (data[nm][1] >= 0) & (data[nm][1] <= 8e-3)
        k = np.argmax(data[nm][3][mm])
        note(ax, f"{s} {data[nm][3][mm][k]:.0f} A", (data[nm][4][mm][k], data[nm][5][mm][k]), xyt)
    text_in(ax, r"$\|\mathbf{i}\|$ = 800 A", -640, 478, coords="data")
    text_in(ax, "voltage limit", -340, 300, coords="data")
    ax.set_xlim(-1000, -150)
    ax.set_ylim(0, 700)
    ax.set_aspect("equal")
    ax.set_xlabel(r"$d$-axis current $i_d$ (A)")
    ax.set_ylabel(r"$q$-axis current $i_q$ (A)")
    ax.legend(loc="upper right", fontsize=6.5)
    ax.text(0.025, 0.965, "8000 r/min", transform=ax.transAxes, ha="left", va="top", fontsize=8,
            bbox=dict(fc="white", ec="none", alpha=0.85, pad=1))
    save(fig, out, "fig_dq_trajectory_v8")


# ---------------------------------------------------------------- Fig. 7 speed sweep
def fig_sweep(main, out):
    speeds = [1500, 4000, 6000, 8000, 10000]
    xs = np.arange(5)
    fig, axs = plt.subplots(1, 3, figsize=(7.2, 2.6), gridspec_kw=dict(wspace=0.30))
    stats = {}
    for nm in TRACE_NAMES:
        g = main[main.name == nm].groupby("n")
        for j, col in enumerate(("over", "ipk_avg", "t90")):
            mu = g[col].mean().reindex(speeds).values
            lo = g[col].min().reindex(speeds).values
            hi = g[col].max().reindex(speeds).values
            s = STY[nm]
            axs[j].errorbar(xs, mu, yerr=[mu - lo, hi - mu], color=s["color"], ls=s["ls"], marker=s["marker"],
                            ms=4, mfc="white", capsize=2, elinewidth=0.6, label=s["label"])
            stats[(nm, col)] = mu
    ig = 1.05 * 800
    axs[1].axhline(ig, color=REFC, ls="--", lw=0.8)
    axs[1].axhline(800, color=REFC, ls=":", lw=0.8)
    text_in(axs[1], r"$I_g$ = 840 A", 0.1, ig + 12, coords="data")
    text_in(axs[1], r"$I_{\max}$ = 800 A", 0.1, 780, coords="data")
    o = lambda nm, c: stats[(nm, c)]
    note(axs[0], f"DCVR {o('DCVR','over')[2]:.1f} N m", (2, o("DCVR", "over")[2]), (2.35, 56))
    note(axs[0], f"{o('DCVR','over')[3]:.1f} N m", (3, o("DCVR", "over")[3]), (3.3, 45))
    note(axs[0], f"ramp {o('Scheduled ramp','over')[2]:.1f} N m", (2, o("Scheduled ramp", "over")[2]), (0.4, 24))
    note(axs[0], f"MPC {o('Constrained MPC','over')[2]:.1f} N m", (2, o("Constrained MPC", "over")[2]), (0.4, 18))
    note(axs[0], f"governor {o('Proposed','over')[3]:.1f} N m", (3, o("Proposed", "over")[3]), (2.6, 12))
    note(axs[1], f"DCVR {o('DCVR','ipk_avg')[3]:.0f} A", (3, o("DCVR", "ipk_avg")[3]), (1.6, 905))
    note(axs[1], f"MPC {o('Constrained MPC','ipk_avg')[4]:.0f} A", (4, o("Constrained MPC", "ipk_avg")[4]), (3.25, 935))
    note(axs[1], f"governor {o('Proposed','ipk_avg')[3]:.0f} A", (3, o("Proposed", "ipk_avg")[3]), (2.9, 560))
    note(axs[1], rf"{o('Proposed','ipk_avg')[4]:.0f} A $<I_g$", (4, o("Proposed", "ipk_avg")[4]), (2.9, 690))
    note(axs[2], f"governor {o('Proposed','t90')[2]:.2f} ms", (2, o("Proposed", "t90")[2]), (0.2, 3.15))
    note(axs[2], f"{o('Proposed','t90')[3]:.2f} ms", (3, o("Proposed", "t90")[3]), (3.3, 3.05))
    note(axs[2], f"ramp {o('Scheduled ramp','t90')[2]:.2f}, {o('Scheduled ramp','t90')[3]:.2f} ms",
         (2, o("Scheduled ramp", "t90")[2]), (2.2, 3.45))
    note(axs[2], f"MPC {o('Constrained MPC','t90')[2]:.2f}, {o('Constrained MPC','t90')[3]:.2f} ms",
         (2, o("Constrained MPC", "t90")[2]), (0.4, 1.12))
    note(axs[2], f"DCVR {o('DCVR','t90')[3]:.2f} ms", (3, o("DCVR", "t90")[3]), (4.25, 1.0), ha="right")
    for ax, L, yl in zip(axs, "abc", ("Torque overshoot (N m)", "Peak current (A)", r"Rise time $t_{90}$ (ms)")):
        ax.set_xticks(xs)
        ax.set_xticklabels(["1.5k", "4k", "6k", "8k", "10k"])
        ax.set_xlim(-0.3, 4.3)
        ax.set_xlabel("Speed (r/min)")
        ax.set_ylabel(yl)
        tag(ax, L)
    axs[0].set_ylim(-2, 62)
    axs[1].set_ylim(380, 1250)
    axs[2].set_ylim(0.9, 3.6)
    axs[1].legend(loc="upper right", fontsize=6.5)
    save(fig, out, "fig_speed_sweep_v8")


# ---------------------------------------------------------------- Fig. 8 trade-off
TRADE = [("DCVR", "#E00000", "o", True), ("Proposed", "#008000", "s", True), ("One-step", "#008000", "v", True),
         ("Tightened", "#008000", "^", True), ("O-inf governor", "0.5", "P", False), ("Constrained MPC", "black", "D", True),
         ("Conditioning AW", "#E00000", "x", False), ("d-priority AW", "#E00000", "+", False),
         ("Ramp 120 kA/s", "#0000FF", "<", True), ("Ramp 400 kA/s", "#0000FF", ">", True),
         ("Scheduled ramp", "#0000FF", "^", True), ("CVPI", "black", "*", False)]
TRADE_LAB = {"Proposed": "Proposed governor", "One-step": "One-step governor", "Tightened": "Tightened governor",
             "O-inf governor": r"$O_\infty$ governor"}


def fig_trade(main, t6, out):
    fig = plt.figure(figsize=(7.2, 5.4))
    gs = fig.add_gridspec(2, 2, height_ratios=(1.0, 1.0), hspace=0.32, wspace=0.22)
    axa, axb, axc = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1]), fig.add_subplot(gs[1, :])
    for ax, n in ((axa, 1500), (axb, 8000)):
        g = main[main.n == n].groupby("name")[["t90", "over"]].mean()
        for nm, c, mk, hollow in TRADE:
            if nm not in g.index:
                continue
            ax.plot(g.loc[nm, "t90"], g.loc[nm, "over"], ls="none", marker=mk, ms=6, mew=1.2, color=c,
                    mfc="white" if hollow else c, label=TRADE_LAB.get(nm, nm), zorder=5)
        ax.set_xlabel(r"Rise time $t_{90}$ (ms)")
        ax.set_ylabel("Torque overshoot (N m)")
    tag(axa, "a", "1500 r/min")
    tag(axb, "b", "8000 r/min")
    axa.set_ylim(0.4, 3.6)
    axa.set_xlim(1.1, 3.3)
    axb.set_xlim(1.0, 3.2)
    axb.set_ylim(-2, 44)
    axa.legend(loc="upper left", bbox_to_anchor=(0.0, 0.9), ncol=2, fontsize=7, handlelength=1.2, columnspacing=0.8)
    text_in(axa, "eight DCVR-based\nmethods overlap", 1.45, 1.25, coords="data")
    axa.annotate("", xy=(1.38, 0.95), xytext=(1.5, 1.12), arrowprops=dict(arrowstyle="-", lw=0.5, color="black"))
    # (c) mismatch cases at 8000 r/min
    cases = ["Rs+50%", "L+20%", "L-20%", "L-30%", "Lq-20%", "psi-10%", "psi-15%", "psi+5%", "Hot", "Vdc-15%",
             "Sat3000", "Sat1500", "Sat800"]
    clab = [r"$R_s$+50%", r"$L$+20%", r"$L$$-$20%", r"$L$$-$30%", r"$L_q$$-$20%", r"$\psi_f$$-$10%", r"$\psi_f$$-$15%",
            r"$\psi_f$+5%", "Hot", r"$V_{dc}$$-$15%", r"$I_s$=3000 A", r"$I_s$=1500 A", r"$I_s$=800 A"]
    names = ["DCVR", "Proposed", "O-inf governor", "Constrained MPC", "Scheduled ramp"]
    tt = t6[t6.n == 8000].set_index(["name", "case"])
    w = 0.16
    for j, nm in enumerate(names):
        vals = [tt.loc[(nm, c), "over"] for c in cases]
        s = STY[nm]
        axc.bar(np.arange(13) + (j - 2) * w, vals, w, color=s["color"] if nm != "O-inf governor" else "0.75",
                edgecolor="black" if nm == "O-inf governor" else s["color"], lw=0.4,
                hatch="////" if nm == "O-inf governor" else None, label=s["label"])
    axc.set_xticks(np.arange(13))
    axc.set_xticklabels(clab, rotation=30, ha="right")
    axc.set_ylabel("Torque overshoot (N m)")
    axc.set_xlim(-0.6, 12.6)
    axc.set_ylim(0, 56)
    axc.grid(axis="x", visible=False)
    tag(axc, "c", "8000 r/min, plant differs from the model")
    axc.legend(loc="upper right", ncol=2, fontsize=7)
    save(fig, out, "fig_trade_v8")


# ---------------------------------------------------------------- Fig. 9 parameter error
def fig_param(main, t6, out):
    ctrl = ["Proposed", "DCVR", "O-inf governor", "Constrained MPC"]
    groups = [(r"$R_s$", [(0, None), (50, "Rs+50%")]),
              (r"$L_d$, $L_q$", [(-30, "L-30%"), (-20, "L-20%"), (0, None), (20, "L+20%")]),
              (r"$\psi_f$", [(-15, "psi-15%"), (-10, "psi-10%"), (0, None), (5, "psi+5%")])]
    tt = t6.set_index(["name", "n", "case"])
    nom = main.groupby(["name", "n"])[["over", "Terr"]].mean()

    def val(nm, n, cs):
        r = nom.loc[(nm, n)] if cs is None else tt.loc[(nm, n, cs)]
        return float(r["over"]), float(r["Terr"])

    lbl = [(0, 0, "DCVR", 0, 8, 26), (0, 1, "DCVR", -20, -10, 22), (0, 1, "Proposed", -30, -26, 14),
           (0, 2, "DCVR", 5, 6.0, 80), (0, 2, "Proposed", 5, 6.0, 16), (1, 0, "DCVR", 0, 8, 17),
           (1, 1, "Constrained MPC", -30, -26, 20), (1, 2, "Constrained MPC", -10, -14.5, 15)]
    zo = {"Proposed": 6, "DCVR": 3, "O-inf governor": 4, "Constrained MPC": 5}
    fig, axs = plt.subplots(2, 3, figsize=(7.2, 4.6), sharey=True, gridspec_kw=dict(wspace=0.06, hspace=0.22))
    rows = []
    for i, n in enumerate((6000, 8000)):
        for j, (pname, pts) in enumerate(groups):
            ax = axs[i, j]
            xs = [p for p, _ in pts]
            span = max(xs) - min(xs)
            for nm in ctrl:
                s = STY[nm]
                v = [val(nm, n, cs) for _, cs in pts]
                ax.plot(xs, [a for a, _ in v], color=s["color"], ls=s["ls"], zorder=zo[nm], label=s["label"])
                for (p, cs), (a, e) in zip(pts, v):
                    ax.plot(p, a, marker=s["marker"], ms=4.5, color=s["color"], mfc="white" if e > 10 else s["color"],
                            mew=1.0, ls="none", zorder=zo[nm] + 0.5)
                    rows.append(dict(speed_rpm=n, parameter=pname, deviation_pct=p, case=cs or "Nominal",
                                     controller=nm, overshoot_Nm=round(a, 3), steady_torque_error_pct=round(e, 3)))
            for r_, c_, nm, dev, tx, ty in lbl:
                if (r_, c_) == (i, j):
                    y = val(nm, n, dict(pts)[dev])[0]
                    note(ax, f"{y:.1f}", (dev, y), (tx, ty), ha="center" if (i, j) == (1, 2) else "left")
            ax.set_yscale("log")
            ax.set_ylim(0.15, 200)
            ax.set_yticks([0.5, 1, 2, 5, 10, 20, 50, 100])
            ax.set_yticklabels(["0.5", "1", "2", "5", "10", "20", "50", "100"])
            ax.minorticks_off()
            ax.set_xticks(xs)
            ax.set_xticklabels([f"+{x}" if x > 0 else f"{x}" for x in xs])
            ax.set_xlim(min(xs) - 0.14 * span, max(xs) + (0.30 if j == 2 else 0.14) * span)
            tag(ax, "abcdef"[3 * i + j], f"{n} r/min, {pname}")
            if i == 1:
                ax.set_xlabel("Parameter deviation (%)")
            if j == 0:
                ax.set_ylabel("Torque overshoot (N m)")
    h = [plt.Line2D([], [], color=STY[nm]["color"], ls=STY[nm]["ls"], marker=STY[nm]["marker"], ms=4.5) for nm in ctrl]
    h.append(plt.Line2D([], [], color="0.3", ls="none", marker="o", mfc="white", ms=4.5))
    axs[1, 0].legend(h, [STY[nm]["label"] for nm in ctrl] + ["steady torque error > 10 %"], loc="lower left",
                     fontsize=6.5, ncol=1, handlelength=2.2)
    save(fig, out, "fig_param_overshoot")
    return pd.DataFrame(rows)


# ---------------------------------------------------------------- Fig. 10 vehicle
def fig_vehicle(tr, out):
    fig, axs = plt.subplots(2, 3, figsize=(7.2, 4.6), gridspec_kw=dict(hspace=0.28, wspace=0.30))
    v1 = {nm: tr[("veh", nm, "V1")][1] for nm in TRACE_NAMES}
    o = v1["DCVR"]
    axs[0, 0].plot(o["t"], o["vref"] * 3.6, color=REFC, lw=0.9, label="Reference")
    for nm in TRACE_NAMES:
        line(axs[0, 0], v1[nm]["t"], v1[nm]["v"] * 3.6, nm, lw=1.2)
        line(axs[1, 0], v1[nm]["t"], movavg(v1[nm]["I"], 100), nm, lw=1.2)
    rows = {nm: tr[("veh", nm, "V1")][0] for nm in TRACE_NAMES}
    text_in(axs[0, 0], "speed error (RMS):\n" + f"{rows['Proposed']['v_rmse_kmh']:.2f} km/h, MPC "
            f"{rows['Constrained MPC']['v_rmse_kmh']:.2f} km/h", 0.5, 0.12, ha="center")
    pk = {nm: movavg(v1[nm]["I"], 100)[100:-100].max() for nm in TRACE_NAMES}
    text_in(axs[1, 0], f"max {pk['Constrained MPC']:.0f} A (MPC),\n{pk['Proposed']:.0f} A (others)", 0.03, 0.80)
    axs[0, 0].set_ylim(0, 80)
    axs[1, 0].set_ylim(0, 150)
    axs[0, 0].set_ylabel("Vehicle speed (km/h)")
    axs[1, 0].set_ylabel(r"Current $\|\mathbf{i}\|$ (A)")
    axs[1, 0].set_xlabel("Time (s)")
    for ax in axs[:, 0]:
        ax.set_xlim(-2, 75)
    for c, scen in ((1, "V2"), (2, "V3")):
        tT, tI = axs[0, c], axs[1, c]
        for nm in TRACE_NAMES:
            o = tr[("veh", nm, scen)][1]
            Ts = o["t"][1] - o["t"][0]
            t = (o["t"] - 0.5) * 1e3
            m = (t >= -20) & (t <= 60)
            if nm == "DCVR":
                tT.plot(t[m], o["Tref"][m], color=REFC, lw=0.9)
            line(tT, t[m], movavg(o["T"], round(1e-3 / Ts))[m], nm, lw=1.2)
            line(tI, t[m], movavg(o["I"], 2)[m], nm, lw=1.2)
        tI.axhline(800, color=REFC, ls=":", lw=0.8)
        text_in(tI, "800 A", -18, 830, coords="data")
        for ax in (tT, tI):
            ax.set_xlim(-20, 60)
        tI.set_xlabel("Time after full-torque demand (ms)")
        tT.set_ylabel("Torque (N m)")
        tI.set_ylabel(r"Current $\|\mathbf{i}\|$ (A)")

    def peak(nm, scen, kind):
        o = tr[("veh", nm, scen)][1]
        Ts = o["t"][1] - o["t"][0]
        t = (o["t"] - 0.5) * 1e3
        m = (t >= 0) & (t <= 60)
        y = movavg(o["T"], round(1e-3 / Ts)) if kind == "T" else movavg(o["I"], 2)
        k = np.argmax(y[m])
        return t[m][k], y[m][k]

    x, y = peak("DCVR", "V2", "T"); note(axs[0, 1], f"DCVR {y:.0f} N m", (x, y), (12, y + 10))
    x, y = peak("Proposed", "V2", "T"); note(axs[0, 1], f"governor {y:.0f} N m", (x, y), (22, y + 45))
    x, y = peak("Constrained MPC", "V2", "T"); note(axs[0, 1], f"MPC {y:.0f} N m", (x, y), (22, y - 60))
    x, y = peak("DCVR", "V3", "T"); note(axs[0, 2], f"DCVR {y:.0f} N m", (x, y), (12, y + 20))
    x, y = peak("Scheduled ramp", "V3", "T"); note(axs[0, 2], f"ramp {y:.0f} N m", (x, y), (22, 610))
    x, y = peak("Proposed", "V3", "T"); note(axs[0, 2], f"governor {y:.0f} N m", (x, y), (26, 500))
    x, y = peak("Constrained MPC", "V3", "T"); note(axs[0, 2], f"MPC {y:.0f} N m", (x, y), (26, 90))
    x, y = peak("DCVR", "V2", "I"); note(axs[1, 1], f"DCVR {y:.0f} A", (x, y), (12, y + 20))
    x, y = peak("Constrained MPC", "V2", "I"); note(axs[1, 1], f"MPC {y:.0f} A", (x, y), (18, 950))
    x, y = peak("Proposed", "V2", "I"); note(axs[1, 1], f"governor {y:.0f} A", (x, y), (24, 560))
    x, y = peak("DCVR", "V3", "I"); note(axs[1, 2], f"DCVR {y:.0f} A", (x, y), (12, y + 20))
    x, y = peak("Scheduled ramp", "V3", "I"); note(axs[1, 2], f"ramp {y:.0f} A", (x, y), (20, 1080))
    x, y = peak("Constrained MPC", "V3", "I"); note(axs[1, 2], f"MPC {y:.0f} A", (x, y), (26, 250))
    x, y = peak("Proposed", "V3", "I"); note(axs[1, 2], f"governor {y:.0f} A", (x, y), (26, 120))
    tags = [("a", "V1 urban"), ("b", "V2 uphill, 100 km/h"), ("c", "V3 wet road, 60 km/h"),
            ("d", "V1 urban, 100 ms average"), ("e", "V2 uphill"), ("f", "V3 wet road")]
    for ax, (L, s) in zip(axs.flat, tags):
        tag(ax, L, s)
    axs[0, 1].set_ylim(0, 420)
    axs[0, 2].set_ylim(0, 800)
    axs[1, 1].set_ylim(250, 1150)
    axs[1, 2].set_ylim(0, 1450)
    h = [plt.Line2D([], [], color=REFC, lw=0.9)] + [plt.Line2D([], [], color=STY[nm]["color"], ls=STY[nm]["ls"], lw=1.2)
                                                   for nm in TRACE_NAMES]
    axs[0, 0].legend(h, ["Reference"] + [STY[nm]["label"] for nm in TRACE_NAMES], loc="upper right", fontsize=6.5,
                     bbox_to_anchor=(1.0, 0.88))
    save(fig, out, "fig_vehicle_v8")


if __name__ == "__main__":
    traces = pickle.load(open(sys.argv[1], "rb"))
    res = Path(sys.argv[2]) if len(sys.argv) > 2 else HERE.parent / "results" / "v8"
    out = Path(sys.argv[3]) if len(sys.argv) > 3 else HERE.parent / "figures_v20"
    sys.path.insert(0, str(HERE))
    import params as P
    m = P.motor_at(3000.0, double=True)
    Vb = m.Vdc / np.sqrt(3)
    motor = dict(p=m.p, Ld=m.Ld, Lq=m.Lq, psi=m.psi, Vb=Vb)
    d, main = load_steps(res)
    t6 = pd.read_csv(res / "table6_v8_all_speeds.csv")
    fig_design(traces, out)
    fig_trace(traces, out, Vb)
    fig_dq(traces, out, motor)
    fig_sweep(main, out)
    fig_trade(main, t6, out)
    fig_param(main, t6, out).to_csv(out / "param_overshoot_data.csv", index=False)
    fig_vehicle(traces, out)
    print("written to", out)
