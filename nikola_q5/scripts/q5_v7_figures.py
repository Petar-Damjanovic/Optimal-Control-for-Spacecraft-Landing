"""Figures of the version 7 controller for the report and the presentation (Question 5).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_v7_figures.py
Writes
  figures/q5_v7_descent.png/.pdf   (a) one solve of the final-descent tube MPC in S02: the free interval of the
                                   lander's centre at every node height, the interval shrunk by the 95 % tube, and
                                   the planned lateral path; (b) the tube half-width over the prediction horizon in
                                   four scenarios of increasing gust strength
  figures/q5_v7_barrier.png/.pdf   S10 seed 227 flown without and with the map-top barrier (ceil_guard): height over
                                   time, the map top, the barrier's reference line and the engine cuts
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

import matplotlib                       # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt         # noqa: E402
from matplotlib.patches import Polygon, Rectangle   # noqa: E402

from lander.geometry import obstacle_polygons      # noqa: E402
from lander.params import P as PARAMS, R_X, LEG_DOWN   # noqa: E402
from lander.scenarios import SCENARIOS, H as H_MAP     # noqa: E402

INK, MUTED, GRID = "#15203A", "#56627A", "#E3E7EE"
# colours checked with the dataviz palette validator (CVD and normal-vision separation, contrast on white)
AMBER, BLUE, FREE, GREY5 = "#B5570F", "#2D6FB5", "#9AA3B2", "#8A93A3"
BLUE_RAMP = ["#7FA8DA", "#4F86C8", "#2D6FB5", "#18467C"]      # light -> dark, by gust strength (ordinal check passed)
HAZ_FILL, HAZ_EDGE, TERRAIN, PAD = "#F2CEDA", "#A3245A", "#D9DCD6", INK
plt.rcParams.update({"font.size": 10.5, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
                     "ytick.color": MUTED, "axes.titlesize": 11.5, "axes.titleweight": "bold",
                     "axes.titlecolor": INK, "axes.spines.top": False, "axes.spines.right": False,
                     "savefig.dpi": 200, "figure.dpi": 100})
OUT = os.path.join(ROOT, "figures")


def descent_figure():
    from landing_mpc import LateralMPC, vertical_profile, prs_sigma
    from lander.wind import engine_powers  # noqa: F401  (same model as the controller)
    sid = "S02"
    spec = SCENARIOS[sid].public_dict()
    mpc = LateralMPC(spec)
    g, m = float(spec["gravity"]), 5.0
    a_min, a_max = PARAMS.rho1 / m, 0.9 * PARAMS.rho2 / m
    # a state at the raised gate of S02 (2.45 m): slightly right of centre, drifting left with the crosswind,
    # the thrust tilted to push right against it, a gust estimate adding to the push
    x0, y0, vx0, vy0, th0, xi = 0.25, 2.45, -0.5, -1.2, -0.12, -0.6
    prof = vertical_profile(y0, vy0, g, a_min, a_max, 2.0, 1.0)
    a_lat = -PARAMS.F * 0.6 * np.sin(th0) / m
    s = np.array([x0, y0, vx0, vy0, th0, 0.0, m])
    u = mpc.solve(s, xi, a_lat, *prof)
    X = np.array(mpc.X.value, float)
    t_go = max(float(prof[0][-1]), 1e-3)
    dt = float(np.clip(t_go / mpc.N, mpc.dt_min, mpc.dt_max))
    tk = dt * np.arange(mpc.N + 1)
    yk = np.interp(tk, prof[0], prof[1])
    lo, hi = mpc.interval(yk)
    r = mpc.kappa * np.interp(tk, mpc.t_tube, mpc.s_tube)

    fig, (ax, bx) = plt.subplots(1, 2, figsize=(11.0, 4.6), gridspec_kw=dict(width_ratios=[1.35, 1.0], wspace=0.28))
    polys, _ = obstacle_polygons(spec)
    n_terrain = sum(b[0] - a[0] > 1e-6 for a, b in zip(spec["terrain"][:-1], spec["terrain"][1:]))
    for j, P in enumerate(polys):
        terrain = j < n_terrain
        ax.add_patch(Polygon(P, closed=True, facecolor=TERRAIN if terrain else HAZ_FILL,
                             edgecolor="#B7BCB4" if terrain else HAZ_EDGE, lw=0.8, zorder=1))
    c = 0.5 * (spec["pad"][0] + spec["pad"][1])
    ax.plot([spec["pad"][0] - c, spec["pad"][1] - c], [-LEG_DOWN, -LEG_DOWN], color=PAD, lw=5, solid_capstyle="butt",
            zorder=3)
    ax.add_patch(Rectangle((x0 - R_X, y0 - LEG_DOWN - 0.05), 2 * R_X, LEG_DOWN + 0.05 + 0.65, fill=False,
                           ls="--", lw=1.0, edgecolor=MUTED, zorder=2))
    XL = (-3.4, 2.6)
    # the corridor of the centre: the free bounds (grey) and the bounds shrunk by the tube (teal), drawn as walls
    # through the node heights; the tightened corridor is shaded; bounds beyond the plot (map edges) are not drawn
    lo_t, hi_t = lo + r, hi - r
    ax.fill_betweenx(yk, np.maximum(lo_t, XL[0] - 1), np.minimum(hi_t, XL[1] + 1), color=BLUE, alpha=0.08, lw=0,
                     zorder=2, step="mid")
    inside = lo > XL[0]
    ax.plot(np.where(inside, lo, np.nan), yk, color=FREE, lw=1.8, drawstyle="steps-mid", zorder=3)
    ax.plot(np.where(inside, lo_t, np.nan), yk, color=BLUE, lw=2.4, drawstyle="steps-mid", zorder=4)
    ax.plot(X, yk, color=AMBER, lw=2.0, marker="o", ms=3.5, zorder=5)
    ax.set_xlim(*XL)
    ax.set_ylim(-0.9, 3.4)
    ax.set_xlabel("lateral position x (m), pad frame")
    ax.set_ylabel("height of the centre of mass y (m)")
    ax.set_title("(a) S02: below 1.45 m the boulder bounds the centre", loc="left")
    ax.grid(color=GRID, lw=0.6, zorder=0)
    # direct labels instead of a legend
    jump = int(np.argmax(np.abs(np.diff(lo)))) if len(lo) > 1 else 0
    ax.annotate("boulder", xy=(-2.45, 0.15), ha="center", va="center", color=HAZ_EDGE, fontsize=10)
    ax.annotate("pad", xy=(0.0, -LEG_DOWN - 0.2), ha="center", va="center", color=INK, fontsize=10)
    ax.annotate("lander's box now", xy=(x0 + R_X, y0 + 0.4), xytext=(x0 + R_X + 0.12, y0 + 0.4), va="center",
                color=MUTED, fontsize=9.5)
    ax.annotate("above 1.45 m: free\nto the map edge", xy=(XL[0] + 0.08, 2.15), color=MUTED, fontsize=9.5,
                va="center")
    ax.annotate("free bound\nof the centre", xy=(lo[jump + 1] - 0.08, 1.15), ha="right", va="center", color=MUTED,
                fontsize=9.5)
    ax.annotate("bound shrunk by the 95 % tube κσ", xy=(lo_t[-1], yk[-1] + 0.03), xytext=(-0.62, -0.3),
                va="center", color=BLUE, fontsize=9.5, arrowprops=dict(arrowstyle="-", color=BLUE, lw=0.7))
    ax.annotate(f"planned path, {mpc.N + 1} nodes", xy=(X[2], yk[2]), xytext=(-2.2, 2.85), color=AMBER,
                fontsize=9.5, arrowprops=dict(arrowstyle="-", color=AMBER, lw=0.7))

    # (b) tube half-width over the horizon, scenarios ordered by gust strength
    order = sorted(["S01", "S09", "S10", "S03"], key=lambda q: SCENARIOS[q].public_dict()["wind"]["gust_std"])
    tt = None
    for colour, q in zip(BLUE_RAMP, order):
        w = SCENARIOS[q].public_dict()["wind"]
        sg, tau = float(w["gust_std"]), max(float(w["gust_tau"]), 1e-3)
        se = min(sg, 0.2 + 0.42 * sg)
        tt, ss = prs_sigma(sg, tau, se)
        keep = tt <= 2.0
        half = mpc.kappa * ss[keep]
        bx.plot(tt[keep], half, color=colour, lw=2.0)
        bx.annotate(f"{q}  gust σ {sg:.1f}", xy=(2.0, half[-1]), xytext=(2.04, half[-1]), va="center",
                    color=INK, fontsize=9.5)
        print(f"{q}: tube half-width at 1 s {np.interp(1.0, tt, mpc.kappa * ss):.3f} m, at 2 s {half[-1]:.3f} m")
    bx.set_xlim(0, 2.0)
    bx.set_ylim(0, None)
    bx.set_xlabel("time ahead in the plan (s)")
    bx.set_ylabel("tube half-width κσ (m)")
    bx.set_title("(b) The tube widens faster in stronger gusts", loc="left")
    bx.grid(color=GRID, lw=0.6)
    fig.savefig(os.path.join(OUT, "q5_v7_descent.png"), bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(OUT, "q5_v7_descent.pdf"), bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"descent: command u0 = {u:+.2f} m/s^2, nodes {mpc.N + 1}, dt {dt:.3f} s, t_go {t_go:.2f} s, "
          f"left bound jumps at node {jump} (y {yk[jump]:.2f} -> {yk[jump + 1]:.2f} m)")


def fly(sid, seed, cfg):
    os.environ["HAZARD_CFG"] = json.dumps(cfg)
    import importlib
    import hazard_cascade
    importlib.reload(hazard_cascade)
    from lander.env import FuelLander
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    pol = hazard_cascade.make_policy(sc.public_dict())
    obs, info = env.reset(seed=seed)
    pol.reset()
    T, Y, cut = [], [], []
    for _ in range(sc.max_steps + 5):
        a = pol.act(obs, info)
        s = np.asarray(info["state"], float)
        T.append(float(info["t"]))
        Y.append(float(s[1]))
        # main engine off in flight: in S10 only the barrier does that (no coasting there)
        cut.append(bool(a[0] <= 0.0 and getattr(pol, "phase", "") in ("POWERED", "TERMINAL")))
        obs, rew, term, trunc, info = env.step(a)
        if term or trunc:
            break
    env.close()
    return np.array(T), np.array(Y), np.array(cut), info["outcome"] or "timeout", float(info["t"])


def barrier_figure(sid="S10", seed=227):
    spec = SCENARIOS[sid].public_dict()
    y_out = H_MAP + 3.0 - (spec["pad"][2] + LEG_DOWN)
    t5, y5, _, out5, end5 = fly(sid, seed, {"ceil_guard": None})
    t7, y7, cut7, out7, end7 = fly(sid, seed, {})
    print(f"barrier: without -> {out5} at {end5:.2f} s, peak {y5.max():.2f} m; with -> {out7} at {end7:.2f} s, "
          f"peak {y7.max():.2f} m, engine cut for {0.02 * cut7.sum():.2f} s; map top {y_out:.2f} m")
    fig, (ax, sx) = plt.subplots(2, 1, figsize=(9.0, 4.6), sharex=True,
                                 gridspec_kw=dict(height_ratios=[5.0, 0.55], hspace=0.08))
    t_end = min(max(end7, end5) + 0.3, 12.0)
    ax.axhline(y_out, color=MUTED, lw=1.0, ls="--")
    ax.axhline(y_out - 3.0, color=MUTED, lw=0.8, ls=":")
    ax.annotate("map top: the episode ends here", xy=(t_end - 0.1, y_out + 0.15), ha="right", color=MUTED,
                fontsize=9.5)
    ax.annotate("barrier line, 3 m below the top", xy=(t_end - 0.1, y_out - 3.0 + 0.15), ha="right",
                color=MUTED, fontsize=9.5)
    ax.plot(t5, y5, color=GREY5, lw=2.0)
    ax.plot(t7, y7, color=AMBER, lw=2.0)
    ax.plot([t5[-1]], [y5[-1]], marker="x", color=INK, ms=8, mew=2)
    ax.annotate(f"without the barrier: leaves the map at {end5:.1f} s", xy=(t5[-1], y5[-1]),
                xytext=(t5[-1] + 0.35, y5[-1] - 0.75), color="#6B7383", fontsize=9.5)
    ax.annotate(f"with the barrier (version 7): lands at {end7:.1f} s", xy=(t7[int(0.55 * len(t7))],
                y7[int(0.55 * len(t7))]), xytext=(t7[int(0.55 * len(t7))] + 0.3, y7[int(0.55 * len(t7))] + 1.6),
                color=AMBER, fontsize=9.5, arrowprops=dict(arrowstyle="-", color=AMBER, lw=0.7))
    ax.set_xlim(0, t_end)
    ax.set_ylim(-0.5, y_out + 0.9)
    ax.set_ylabel("height of the centre (m)")
    ax.set_title(f"{sid} Storm Gauntlet, seed {seed}: the engine cuts keep the climb under the map top", loc="left")
    ax.grid(color=GRID, lw=0.6)
    # engine cuts of the run with the barrier, as a strip under the height plot
    sx.fill_between(t7, 0, cut7.astype(float), step="mid", color=BLUE, lw=0)
    sx.set_ylim(0, 1)
    sx.set_yticks([])
    sx.spines["left"].set_visible(False)
    sx.set_xlabel("time (s)")
    sx.annotate(f"engine cut by the barrier ({0.02 * cut7.sum():.1f} s in short bursts)",
                xy=(2.3, 0.5), va="center", color=BLUE, fontsize=9.5)
    fig.savefig(os.path.join(OUT, "q5_v7_barrier.png"), bbox_inches="tight", facecolor="white")
    fig.savefig(os.path.join(OUT, "q5_v7_barrier.pdf"), bbox_inches="tight", facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    descent_figure()
    barrier_figure()
