"""Question 5.3: failure analysis of one episode -- every accepted plan next to the flown trajectory.

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_failure_plot.py S05 0 [tag]           # scenario, seed (training seeds 0-999), file-name tag
    (set HAZARD_CFG='{"lat_priority": false}' etc. to replay an earlier configuration)
    python scripts/q5_failure_plot.py S05 --summary 0:20    # one line per seed, no figure
Writes figures/q5_failure_<scenario>_seed<seed>.png/.pdf with
  (a) the map near the pad: inflated hazards (dashed), every accepted plan (thin, coloured by time) and the flown
      path of the centre of mass (thick), with the outcome;
  (b) lateral position x(t): flown, and the plan reference the tracker was following, with the flight phases;
  (c) lateral wind: true value (simulator, for the analysis only) and the controller's estimate.
The true wind is read from the simulator here for the analysis only; the policy never sees it.
"""
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))
from lander.env import FuelLander                      # noqa: E402
from lander.scenarios import SCENARIOS                 # noqa: E402
from lander.params import LEG_DOWN                     # noqa: E402
from hazard_cascade import make_policy                 # noqa: E402


def fly(sid, seed):
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    pol = make_policy(sc.public_dict())
    obs, info = env.reset(seed=seed)
    pol.reset()
    rec = []
    for k in range(sc.max_steps + 5):
        a = pol.act(obs, info)
        s = np.asarray(info["state"], float)
        ref = pol._reference(s)[1] if (pol.plan is not None and pol.phase == "POWERED") else None
        rec.append(dict(t=info["t"], s=s.copy(), phase=pol.phase, wind=env.wind_now, w_hat=pol.w_hat,
                        x_ref=np.nan if ref is None else ref[0], gate_x=np.nan if pol.plan is None else pol.plan["p"][-1, 0]))
        obs, r, term, trunc, info = env.step(a)
        if term or trunc:
            break
    env.close()
    return sc, pol, rec, info["outcome"] or "timeout", env.fuel


def summary(sid, seeds):
    print(f"{sid}: gate / terminal start / failure, per seed")
    for seed in seeds:
        sc, pol, rec, outcome, fuel = fly(sid, seed)
        term = [r for r in rec if r["phase"] == "TERMINAL"]
        t0 = term[0] if term else None
        bias = np.mean([r["w_hat"] - r["wind"] for r in term]) if term else np.nan
        bias_p = np.mean([r["w_hat"] - r["wind"] for r in rec if r["phase"] == "POWERED"])
        last = rec[-1]["s"]
        print(f"  seed {seed:3d} {outcome:8s} fuel {fuel:4.2f} | gate y {pol.y_gate:.2f} last plan x_N "
              f"{rec[-1]['gate_x'] if np.isfinite(rec[-1]['gate_x']) else float('nan'):+.2f} | terminal at "
              + (f"t {t0['t']:5.2f} x {t0['s'][0]:+.2f} y {t0['s'][1]:.2f} vx {t0['s'][2]:+.2f} vy {t0['s'][3]:+.2f}" if t0 else "never")
              + f" | end x {last[0]:+.2f} y {last[1]:.2f} vx {last[2]:+.2f} | w_hat - wind: powered {bias_p:+.2f}, terminal {bias:+.2f}")


def figure(sid, seed, tag=None):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon
    from lander.plot import draw_map
    from lander.style import C, apply

    sc, pol, rec, outcome, fuel = fly(sid, seed)
    apply()
    off = np.array([sc.pad_center, sc.pad[2] + LEG_DOWN])
    t = np.array([r["t"] for r in rec])
    S = np.array([r["s"] for r in rec])
    fig = plt.figure(figsize=(6.5, 5.2))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.15, 1], hspace=0.45, wspace=0.35)
    ax = fig.add_subplot(gs[:, 0])
    draw_map(ax, sc, label=False)
    for O in pol.obstacles:
        ax.add_patch(Polygon(O + off, closed=True, fill=False, ec="#d03b3b", lw=0.6, ls=(0, (3, 2)), zorder=2))
    corridor = sorted({i for _, plan in pol.history if plan.get("seq") for i in plan["seq"]})
    for i in corridor:                                # GCS guidance: the safe regions the plans were confined to
        ax.add_patch(Polygon(pol.regions[i] + off, closed=True, fc=C["blue"], alpha=0.07, ec=C["blue"], lw=0.5,
                             zorder=1))
    cmap = plt.get_cmap("Blues")
    for j, (k, plan) in enumerate(pol.history):
        ax.plot(*(plan["p"] + off).T, color=cmap(0.35 + 0.6 * j / max(len(pol.history) - 1, 1)), lw=0.7, zorder=3)
    ax.plot(*(S[:, :2] + off).T, color=C["orange"], lw=1.8, zorder=4)
    ax.plot(*(S[-1, :2] + off), "x", color=C["ink"], ms=7, mew=2, zorder=5)
    ax.set_xlim(sc.pad_center - 7, sc.pad_center + 7)
    ax.set_ylim(sc.pad[2] - 1.5, 13.5)
    ax.set_aspect("equal")
    ax.set_title(f"(a) {sid} seed {seed}{f' ({tag})' if tag else ''}: {outcome}", loc="left")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [Line2D([], [], color=cmap(0.7), lw=0.9, label="plans (every replan)"),
               Line2D([], [], color=C["orange"], lw=1.8, label="flown path"),
               Line2D([], [], color="#d03b3b", lw=0.6, ls=(0, (3, 2)), label="inflated hazards")]
    if corridor:
        handles.append(Patch(fc=C["blue"], alpha=0.2, ec=C["blue"], lw=0.5, label="GCS corridor regions"))
    ax.legend(handles=handles, loc="upper left", fontsize=7)

    ax = fig.add_subplot(gs[0, 1])
    term = np.array([r["phase"] == "TERMINAL" for r in rec])
    if term.any():
        ax.axvspan(t[term][0], t[-1], color="#ebe9e3", lw=0, zorder=0)
        ax.text(t[term][0], 0.97, " terminal", transform=ax.get_xaxis_transform(), va="top", fontsize=7, color=C["ink2"])
    ax.plot(t, S[:, 0], color=C["orange"], lw=1.4, label="flown")
    ax.plot(t, [r["x_ref"] for r in rec], color=C["blue"], lw=1.0, label="plan reference")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("x (m), pad frame")
    ax.set_title("(b) Lateral position", loc="left")
    ax.legend(fontsize=7, loc="lower right")

    ax = fig.add_subplot(gs[1, 1], sharex=fig.axes[1])
    ax.plot(t, [r["wind"] for r in rec], color=C["ink2"], lw=1.0, label="true wind")
    ax.plot(t, [r["w_hat"] for r in rec], color=C["blue"], lw=1.2, label="estimate")
    ax.set_xlabel("time (s)")
    ax.set_ylabel(r"lateral wind (m/s$^2$)")
    ax.set_title("(c) Wind and its estimate", loc="left")
    ax.legend(fontsize=7, loc="lower right")
    name = f"q5_failure_{sid}_seed{seed}" + (f"_{tag}" if tag else "")
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(ROOT, "figures", f"{name}.{ext}"))
    print(f"{sid} seed {seed}: {outcome}, fuel {fuel:.2f} s -> figures/{name}.png / .pdf")


if __name__ == "__main__":
    import warnings
    warnings.filterwarnings("ignore")
    sid = sys.argv[1]
    if len(sys.argv) > 2 and sys.argv[2] == "--summary":
        a, b = map(int, sys.argv[3].split(":"))
        summary(sid, range(a, b))
    else:
        figure(sid, int(sys.argv[2]), sys.argv[3] if len(sys.argv) > 3 else None)
