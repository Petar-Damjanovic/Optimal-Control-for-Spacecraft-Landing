"""Question 5: figures of the two methods in the submitted controller (submissions/hazard_cascade.py, CONFIG).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_paper_figures.py
Writes
  figures/q5_gcs_corridors.png/.pdf  per scenario: the convex safe regions covering the free space of the centre of
      mass (hazards and terrain inflated by the lander's bounding box), the GCS shortest path from the nominal start to
      the gate, the regions of its sequence, and the gap between the rounded path and the convex relaxation;
  figures/q5_wdro_margins.png/.pdf   (a) the tracking errors of one scenario with their direction-dependent DR-CVaR
      envelope, (b) the margin of every scenario as a function of the direction of the obstacle;
and prints the numbers behind them.
"""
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
from lander.scenarios import SCENARIOS                # noqa: E402
from lander.geometry import to_pad                    # noqa: E402
from lander.params import LEG_DOWN                    # noqa: E402
from lander.plot import draw_map                      # noqa: E402
from lander.style import C, apply                     # noqa: E402
from hazard_cascade import make_policy, CONFIG        # noqa: E402
from wdro import DRMargin, load_samples               # noqa: E402


def gcs_figure():
    fig, axs = plt.subplots(2, 5, figsize=(13.5, 5.6))
    print("GCS corridors (submitted inflation: bounding box + margin "
          f"{CONFIG['margin']} m), nominal start -> gate")
    for ax, (sid, sc) in zip(axs.ravel(), SCENARIOS.items()):
        spec = sc.public_dict()
        pol = make_policy(spec)
        off = np.array([sc.pad_center, sc.pad[2] + LEG_DOWN])
        draw_map(ax, sc, label=False)
        for O in pol.obstacles:
            ax.add_patch(Polygon(O + off, closed=True, fill=False, ec=C["red"], lw=0.5, ls=(0, (3, 2)), zorder=2))
        res = None
        if pol.gcs is not None:
            for R in pol.regions:
                ax.add_patch(Polygon(R + off, closed=True, fc=C["blue"], alpha=0.07, ec=C["blue"], lw=0.4, zorder=1))
            start = to_pad(spec, [sc.start[:2]])[0]
            res = pol.gcs.plan(start)
        if res is not None:
            for i in res["seq"]:
                ax.add_patch(Polygon(pol.regions[i] + off, closed=True, fill=False, ec=C["blue"], lw=1.2, zorder=3))
            ax.plot(*(res["waypoints"] + off).T, "-o", color=C["ink"], ms=2.5, lw=1.3, zorder=4)
            ax.plot(*(np.array([0.0, pol.y_gate]) + off), "s", color=C["aqua"], ms=5, zorder=5)
            gap = max(res["gap"], 0.0)
            ax.set_title(f"{sid}: {len(pol.regions)} regions, gap {100 * gap:.1f}%", fontsize=9, loc="left")
            print(f"  {sid}: {len(pol.regions)} regions, {len(pol.gcs.edges)} edges, sequence {res['seq']}, "
                  f"length + climb cost {res['c_round']:.2f} (relaxation {res['c_relax']:.2f}, gap {100 * gap:.2f}%)")
        else:
            ax.set_title(f"{sid}: no corridor", fontsize=9, loc="left")
        ax.set_ylim(sc.pad[2] - 2.0, 13.8)
        ax.tick_params(labelsize=7)
    handles = [Patch(fc=C["blue"], alpha=0.25, ec=C["blue"], lw=0.4, label="convex safe regions"),
               Patch(fill=False, ec=C["blue"], lw=1.2, label="regions of the GCS path"),
               Line2D([], [], color=C["ink"], marker="o", ms=2.5, lw=1.3, label="GCS shortest path"),
               Line2D([], [], color=C["aqua"], marker="s", ls="", ms=5, label="gate"),
               Line2D([], [], color=C["red"], lw=0.5, ls=(0, (3, 2)), label="inflated hazards and terrain")]
    fig.legend(handles=handles, loc="lower center", ncol=5, fontsize=8)
    fig.subplots_adjust(left=0.03, right=0.99, top=0.95, bottom=0.12, hspace=0.3, wspace=0.12)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(ROOT, "figures", f"q5_gcs_corridors.{ext}"))
    print("  -> figures/q5_gcs_corridors.png / .pdf")


def wdro_figure(focus="S10"):
    eta, eps = CONFIG["dr_eta"], CONFIG["dr_eps"]
    ang = np.radians(np.arange(-180, 181, 1.0))
    d = np.c_[np.cos(ang), np.sin(ang)]                 # direction from the lander towards the obstacle
    fig = plt.figure(figsize=(9.0, 3.9))
    gs = fig.add_gridspec(1, 2, width_ratios=[1, 1.45], wspace=0.3)

    ax = fig.add_subplot(gs[0, 0])
    S = load_samples(focus).astype(float)
    m = DRMargin(S, eta=eta, eps=eps)(-d)                # half-plane normal n = -d
    ax.scatter(S[:, 0], S[:, 1], s=2, color=C["ink2"], alpha=0.15, lw=0, rasterized=True)
    ax.plot(m * d[:, 0], m * d[:, 1], color=C["blue"], lw=1.8)
    u = CONFIG.get("margin", 0.0)
    th = np.linspace(0, 2 * np.pi, 200)
    ax.plot(0.2 * np.cos(th), 0.2 * np.sin(th), color=C["orange"], lw=1.2, ls=(0, (4, 2)))
    ax.set_aspect("equal")
    lim = 1.15 * max(np.max(m), 0.25)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_xlabel(r"$\xi_x$ (m)")
    ax.set_ylabel(r"$\xi_y$ (m)")
    ax.set_title(f"(a) {focus}: tracking errors and margins", loc="left")

    ax = fig.add_subplot(gs[0, 1])
    deg = np.degrees(ang)
    print(f"WDRO margins (eta {eta}, eps {eps} -> eps/eta = {eps / eta:.3f} m), obstacle to the right / above / "
          "left / below:")
    for sid in SCENARIOS:
        mm = DRMargin(load_samples(sid).astype(float), eta=eta, eps=eps)(-d)
        ax.plot(deg, 100 * mm, color=C["blue"] if sid == focus else C["ink2"], lw=1.6 if sid == focus else 0.7,
                alpha=1.0 if sid == focus else 0.55, zorder=3 if sid == focus else 2)
        k = [180, 270, 0, 90]                                       # indices of 0, 90, -180, -90 deg
        print(f"  {sid}: " + " / ".join(f"{100 * mm[i]:.1f}" for i in k) + " cm")
    ax.axhline(20, color=C["orange"], lw=1.2, ls=(0, (4, 2)))
    ax.set_xticks([-180, -90, 0, 90, 180])
    ax.set_xticklabels(["left", "below", "right", "above", "left"])
    ax.set_xlim(-180, 180)
    ax.set_ylim(0, None)
    ax.set_xlabel("direction of the obstacle seen from the lander")
    ax.set_ylabel("margin (cm)")
    ax.set_title("(b) Margin by direction, every scenario", loc="left")
    fig.legend(handles=[Line2D([], [], color=C["ink2"], marker="o", ls="", ms=3, alpha=0.5,
                               label=fr"{focus} samples $\xi = r_{{flown}} - r_{{plan}}$"),
                        Line2D([], [], color=C["blue"], lw=1.8,
                               label=fr"{focus} DR-CVaR margin ($\eta$ = {eta}, $\varepsilon$ = {eps} m)"),
                        Line2D([], [], color=C["ink2"], lw=0.7, alpha=0.55, label="other scenarios"),
                        Line2D([], [], color=C["orange"], lw=1.2, ls=(0, (4, 2)), label="fixed 0.2 m margin")],
               loc="lower center", ncol=4, fontsize=7.5, bbox_to_anchor=(0.5, -0.02))
    fig.subplots_adjust(bottom=0.24)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(ROOT, "figures", f"q5_wdro_margins.{ext}"))
    print("  -> figures/q5_wdro_margins.png / .pdf")


if __name__ == "__main__":
    apply()
    wdro_figure()
    gcs_figure()
