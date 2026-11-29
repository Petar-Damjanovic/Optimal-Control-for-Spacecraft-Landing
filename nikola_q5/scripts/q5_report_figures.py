"""Question 5: the two figures of the report section (printed at 16 cm width, so drawn at that size).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_report_figures.py [gcs] [failure]
Writes
  figures/q5_report_gcs.png/.pdf      the GCS corridor decomposition of every map: the convex safe regions of the
                                      centre of mass (hazards and terrain inflated by the lander's bounding box), the
                                      GCS shortest path from the nominal start to the gate, the regions of its
                                      sequence and the gap between the rounded path and the convex relaxation
                                      (same content as figures/q5_gcs_corridors.png, laid out for the report)
  figures/q5_report_failure.png/.pdf  failure analysis of S03 seed 100 under the submitted controller (v8):
                                      (a) every accepted plan, the flown path and the descent MPC's predictions,
                                      (b) the lateral wind and its online estimate, (c) the lateral acceleration in
                                      the final descent: MPC command, its authority bound, what the engine delivered
and prints the numbers quoted in the report. The true wind is read from the simulator for the analysis only; the
policy never sees it.
"""
import json
import os
import sys
import warnings

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))
warnings.filterwarnings("ignore")
import matplotlib                                     # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt                       # noqa: E402
from matplotlib.lines import Line2D                   # noqa: E402
from matplotlib.patches import Polygon, Patch         # noqa: E402

from lander.geometry import to_pad                    # noqa: E402
from lander.params import P as PARAMS, LEG_DOWN       # noqa: E402
from lander.plot import draw_map                      # noqa: E402
from lander.scenarios import SCENARIOS                # noqa: E402
from lander.style import C, apply                     # noqa: E402

OUT = os.path.join(ROOT, "figures")
FS = 7.5                                              # font size at print scale (body text is 11 pt)


def style():
    apply()
    plt.rcParams.update({"font.size": FS, "axes.titlesize": FS + 0.5, "axes.labelsize": FS,
                         "xtick.labelsize": FS - 0.5, "ytick.labelsize": FS - 0.5, "legend.fontsize": FS - 0.5,
                         "axes.titlepad": 3.0, "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
                         "lines.linewidth": 1.2, "axes.linewidth": 0.6, "grid.linewidth": 0.4,
                         "xtick.major.width": 0.5, "ytick.major.width": 0.5, "xtick.major.size": 2.5,
                         "ytick.major.size": 2.5})


# --------------------------------------------------------------------------------------------- GCS corridors
def gcs_figure(sids=None):
    # the corridor decomposition depends on the map only: build the GCS cascade in every scenario (the three
    # scenarios flown by the other controller included), with the submitted inflation and margins.
    # sids=None: all ten maps (2 x 5); otherwise one row with the given maps (the report: five maps of controller A)
    os.environ["HAZARD_CFG"] = json.dumps({"switch": None, "scenario_tuned": False})
    from hazard_cascade import make_policy
    style()
    items = list(SCENARIOS.items()) if sids is None else [(s, SCENARIOS[s]) for s in sids]
    rows = 2 if sids is None else 1
    fig, axs = plt.subplots(rows, 5, figsize=(6.6, 2.75 if rows == 2 else 1.55))
    print("GCS corridors, nominal start -> gate")
    for j, (ax, (sid, sc)) in enumerate(zip(np.atleast_1d(axs).ravel(), items)):
        j = j if rows == 2 else j + 5                 # one row: label it like the bottom row
        spec = sc.public_dict()
        pol = make_policy(spec)
        off = np.array([sc.pad_center, sc.pad[2] + LEG_DOWN])
        draw_map(ax, sc, label=False)
        for line in ax.lines:                         # thinner terrain line and pad at this scale
            line.set_linewidth(0.6 if line.get_linewidth() < 2 else 2.5)
        for p in ax.patches:
            p.set_linewidth(0.5)
        for O in pol.obstacles:
            ax.add_patch(Polygon(O + off, closed=True, fill=False, ec=C["red"], lw=0.35, ls=(0, (2.5, 1.5)), zorder=2))
        for R in pol.regions:
            ax.add_patch(Polygon(R + off, closed=True, fc=C["blue"], alpha=0.07, ec=C["blue"], lw=0.3, zorder=1))
        start = to_pad(spec, [sc.start[:2]])[0]
        res = pol.gcs.plan(start)
        for i in res["seq"]:
            ax.add_patch(Polygon(pol.regions[i] + off, closed=True, fill=False, ec=C["blue"], lw=0.8, zorder=3))
        ax.plot(*(res["waypoints"] + off).T, "-o", color=C["ink"], ms=1.6, lw=0.9, zorder=4)
        ax.plot(*(np.array([0.0, pol.y_gate]) + off), "s", color=C["aqua"], ms=3.2, zorder=5)
        gap = max(res["gap"], 0.0)
        ax.set_title(f"{sid}: {len(pol.regions)} regions, gap {100 * gap:.1f}%", loc="left", fontsize=FS - 0.5,
                     fontweight="normal")
        print(f"  {sid}: {len(pol.regions)} regions, {len(pol.gcs.edges)} edges, sequence {res['seq']}, "
              f"gap {100 * gap:.2f}%")
        ax.set_xlim(0, 20)
        ax.set_ylim(sc.pad[2] - 2.0, 13.8)
        ax.set_xticks([0, 10, 20])
        ax.set_yticks([2, 6, 10])
        ax.grid(False)
        if j % 5:
            ax.set_yticklabels([])
        if j < 5:
            ax.set_xticklabels([])
        else:                                         # keep "20" and the next panel's "0" apart
            labels = ax.set_xticklabels(["0", "10", "20"])
            labels[0].set_ha("left")
            labels[-1].set_ha("right")
    handles = [Patch(fc=C["blue"], alpha=0.25, ec=C["blue"], lw=0.3, label="convex safe regions"),
               Patch(fill=False, ec=C["blue"], lw=0.8, label="regions of the GCS path"),
               Line2D([], [], color=C["ink"], marker="o", ms=1.6, lw=0.9, label="GCS shortest path"),
               Line2D([], [], color=C["aqua"], marker="s", ls="", ms=3.2, label="gate"),
               Line2D([], [], color=C["red"], lw=0.5, ls=(0, (2.5, 1.5)), label="inflated hazards and terrain")]
    fig.legend(handles=handles, loc="lower center", ncol=5, frameon=False,
               bbox_to_anchor=(0.5, -0.025 if rows == 2 else -0.09), handlelength=1.6, columnspacing=1.2)
    if rows == 2:
        fig.subplots_adjust(left=0.035, right=0.995, top=0.94, bottom=0.12, hspace=0.32, wspace=0.08)
    else:
        fig.subplots_adjust(left=0.035, right=0.995, top=0.88, bottom=0.2, wspace=0.08)
    name = "q5_report_gcs" if sids is None else "q5_report_gcs_row"
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"))
    plt.close(fig)
    print(f"  -> figures/{name}.png / .pdf")


# --------------------------------------------------------------------------------------------- failure analysis
def fly_logged(sid, seed):
    """Fly one episode with the submitted configuration, logging the descent MPC's internals at every step."""
    os.environ["HAZARD_CFG"] = "{}"
    import landing_mpc
    from lander.env import FuelLander
    from lander.wind import engine_powers
    from hazard_cascade import make_policy
    log = []
    orig = landing_mpc.LateralMPC.solve

    def solve(self, s, xi_hat, a_lat_now, prof_t, prof_y, prof_ath):
        u = orig(self, s, xi_hat, a_lat_now, prof_t, prof_y, prof_ath)
        p = self.p
        t_go = max(float(prof_t[-1]), 1e-3)
        dt = float(np.clip(t_go / self.N, self.dt_min, self.dt_max))
        yk = np.interp(dt * np.arange(self.N + 1), prof_t, prof_y)
        slack = max(float(np.max(np.maximum(p["lo"].value - self.X.value, 0.0))),
                    float(np.max(np.maximum(self.X.value - p["hi"].value, 0.0)))) if self.X.value is not None else np.nan
        log.append(dict(u=u, umax=float(p["umax"].value[0]), X=None if self.X.value is None else self.X.value.copy(),
                        yk=yk, lo=p["lo"].value.copy(), hi=p["hi"].value.copy(), slack=slack))
        return u

    landing_mpc.LateralMPC.solve = solve
    try:
        sc = SCENARIOS[sid]
        env = FuelLander(sc)
        pol = make_policy(sc.public_dict())
        obs, info = env.reset(seed=seed)
        pol.reset()
        rec = []
        for _ in range(sc.max_steps + 5):
            n = len(log)
            a = pol.act(obs, info)
            s = np.asarray(info["state"], float)
            pm, _ = engine_powers(a)
            rec.append(dict(t=float(info["t"]), s=s.copy(), phase=pol.phase, wind=float(env.wind_now),
                            w_hat=float(pol.w_hat), a_thx=-PARAMS.F * pm * np.sin(s[4]) / s[6],
                            mpc=log[-1] if len(log) > n else None))
            obs, _, term, trunc, info = env.step(a)
            if term or trunc:
                break
        outcome = info["outcome"] or "timeout"
        env.close()
    finally:
        landing_mpc.LateralMPC.solve = orig
    return sc, pol, rec, outcome


def failure_figure(sid="S03", seed=100):
    sc, pol, rec, outcome = fly_logged(sid, seed)
    style()
    off = np.array([sc.pad_center, sc.pad[2] + LEG_DOWN])
    t = np.array([r["t"] for r in rec])
    S = np.array([r["s"] for r in rec])
    term = np.array([r["phase"] == "TERMINAL" for r in rec])
    k_term = int(np.argmax(term))
    mpc = [(r["t"], r["mpc"]) for r in rec if r["mpc"] is not None]
    k_inf = next(i for i, (_, m) in enumerate(mpc) if m["slack"] > 1e-3)        # first infeasible MPC solve
    t_inf = mpc[k_inf][0]
    xi = np.array([r["wind"] for r in rec]) - sc.wind.mean
    print(f"{sid} seed {seed}: {outcome} at t = {t[-1]:.2f} s")
    print(f"  terminal descent from t = {t[k_term]:.2f} s at x = {S[k_term, 0]:+.2f}, y = {S[k_term, 1]:.2f}, "
          f"vx = {S[k_term, 2]:+.2f}, vy = {S[k_term, 3]:+.2f} (pad frame)")
    print(f"  largest gust xi = {xi.max():.2f} m/s^2 = {xi.max() / sc.wind.gust_std:.2f} sigma; largest estimate lag "
          f"{np.max(np.array([r['wind'] - r['w_hat'] for r in rec])):.2f} m/s^2")
    print(f"  MPC: first infeasible solve at t = {t_inf:.2f} s ({t[-1] - t_inf:.2f} s before contact); "
          f"|u| at the bound in {np.mean([abs(m['u']) >= 0.98 * m['umax'] for _, m in mpc]) * 100:.0f} % of the solves")
    print(f"  final descent: peak x = {S[term, 0].max():+.2f} m; tilt {np.degrees(S[k_term, 4]):+.1f} -> "
          f"{np.degrees(S[term, 4].max()):+.1f} deg")
    net = np.array([r["a_thx"] + r["wind"] for r in rec])[term]
    print(f"  final descent: mean net lateral acceleration (thrust + wind) {net.mean():+.2f} m/s^2")

    fig = plt.figure(figsize=(6.6, 1.9))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.12, 1.0, 1.0], wspace=0.36)
    # (a) map
    ax = fig.add_subplot(gs[0])
    draw_map(ax, sc, label=False)
    for line in ax.lines:
        line.set_linewidth(0.7 if line.get_linewidth() < 2 else 3.0)
    for O in pol.obstacles:
        ax.add_patch(Polygon(O + off, closed=True, fill=False, ec=C["red"], lw=0.45, ls=(0, (2.5, 1.5)), zorder=2))
    corridor = sorted({i for _, plan in pol.history if plan.get("seq") for i in plan["seq"]})
    for i in corridor:
        ax.add_patch(Polygon(pol.regions[i] + off, closed=True, fc=C["blue"], alpha=0.06, ec=C["blue"], lw=0.4,
                             zorder=1))
    cmap = plt.get_cmap("Blues")
    for j, (_, plan) in enumerate(pol.history):
        ax.plot(*(plan["p"] + off).T, color=cmap(0.35 + 0.6 * j / max(len(pol.history) - 1, 1)), lw=0.6, zorder=3)
    _, m = mpc[k_inf]                                 # the first descent-MPC solve that reports infeasibility
    ax.plot(m["X"] + off[0], m["yk"] + off[1], color=C["ink"], lw=1.0, ls=(0, (2.5, 1.2)), zorder=6)
    ax.plot(*(S[:, :2] + off).T, color=C["orange"], lw=1.4, zorder=5)
    ax.plot(*(S[k_term, :2] + off), "o", color=C["orange"], ms=3.2, mec="white", mew=0.5, zorder=6)
    ax.plot(*(S[-1, :2] + off), "x", color=C["ink"], ms=5, mew=1.4, zorder=6)
    ax.set_xlim(sc.pad_center - 4.2, sc.pad_center + 5.2)
    ax.set_ylim(sc.pad[2] - 1.2, 14.2)
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("(a) Plans and flown path", loc="left")
    handles = [Line2D([], [], color=cmap(0.7), lw=0.8, label="plans (each replan)"),
               Line2D([], [], color=C["orange"], lw=1.4, label="flown"),
               Line2D([], [], color=C["ink"], lw=1.0, ls=(0, (2.5, 1.2)), label=f"MPC prediction, {t_inf:.2f} s"),
               Line2D([], [], color=C["red"], lw=0.6, ls=(0, (2.5, 1.5)), label="inflated hazards")]
    ax.legend(handles=handles, loc="upper left", handlelength=1.5, borderaxespad=0.2, labelspacing=0.25)
    # (b) wind
    bx = fig.add_subplot(gs[1])
    band = 1.645 * sc.wind.gust_std
    bx.axvspan(t[k_term], t[-1], color="#efede8", lw=0, zorder=0)
    for b in (-band, band):
        bx.axhline(sc.wind.mean + b, color=C["ink2"], lw=0.5, ls=(0, (2, 1.5)), zorder=1)
    bx.plot(t, [r["wind"] for r in rec], color=C["ink2"], lw=0.8, label="true wind")
    bx.plot(t, [r["w_hat"] for r in rec], color=C["blue"], lw=1.1, label="estimate")
    bx.text(0.05, sc.wind.mean + band + 0.08, r"$\bar w \pm 1.645\,\sigma_\xi$", fontsize=FS - 1,
            color=C["ink2"], va="bottom")
    bx.text(t[k_term] + 0.05, 4.75, "final\ndescent", fontsize=FS - 1, color=C["ink2"], va="top")
    bx.set_xlabel("time (s)")
    bx.set_ylabel(r"lateral wind (m/s$^2$)")
    bx.set_ylim(-1.6, 4.9)
    bx.set_title("(b) Wind and its estimate", loc="left")
    bx.legend(loc="upper left", handlelength=1.5, borderaxespad=0.2, labelspacing=0.2)
    # (c) lateral acceleration in the final descent
    cx = fig.add_subplot(gs[2])
    tm = np.array([tt for tt, _ in mpc])
    cx.plot(tm, [-m["umax"] for _, m in mpc], color="#c9c7c0", lw=3.2, solid_capstyle="butt",
            label="authority bound")
    cx.plot(tm, [m["u"] for _, m in mpc], color=C["blue"], lw=1.0, label="MPC command")
    sel = t >= t[k_term] - 0.3
    cx.plot(t[sel], np.array([r["a_thx"] for r in rec])[sel], color=C["orange"], lw=1.1, label="engine delivered")
    cx.plot(t[sel], np.array([r["a_thx"] + r["wind"] for r in rec])[sel], color=C["ink"], lw=0.8,
            label="net (with wind)")
    cx.axhline(0.0, color=C["ink2"], lw=0.4)
    cx.axvline(t_inf, color=C["red"], lw=0.7, ls=(0, (1, 1.2)))
    cx.text(t_inf - 0.03, -8.5, "MPC infeasible", fontsize=FS - 1, color=C["red"], va="bottom", ha="right")
    cx.set_xlim(t[k_term] - 0.3, t[-1] + 0.02)
    cx.set_ylim(-8.7, 8.2)
    cx.set_xlabel("time (s)")
    cx.set_ylabel(r"lateral accel. (m/s$^2$)")
    cx.set_title("(c) Lateral authority", loc="left")
    cx.legend(loc="upper right", handlelength=1.5, borderaxespad=0.2, labelspacing=0.15)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(OUT, f"q5_report_failure.{ext}"))
    plt.close(fig)
    print("  -> figures/q5_report_failure.png / .pdf")


if __name__ == "__main__":
    which = sys.argv[1:] or ["gcs", "failure"]
    if "failure" in which:
        failure_figure()
    if "gcs" in which:
        gcs_figure()
    if "gcsrow" in which:
        gcs_figure(["S02", "S04", "S06", "S09", "S10"])
