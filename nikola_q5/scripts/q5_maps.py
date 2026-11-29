"""Question 5: fly a policy on every scenario and draw the flown trajectories on the scenario maps.

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_maps.py [policy_source] [n_seeds] [name]
(defaults: submissions/submission.py, 50 training seeds 0..49, name "tuned").
Writes figures/q5_maps_<name>.png/.pdf (one panel per scenario, trajectories coloured by outcome) and
results/q5_maps_<name>.md (outcome counts and which hazard was hit, per scenario).
"""
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)

SOURCE = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "submissions", "submission.py")
N_SEEDS = int(sys.argv[2]) if len(sys.argv) > 2 else 50
NAME = sys.argv[3] if len(sys.argv) > 3 else "tuned"
OUTCOMES = ["success", "off_pad", "hazard", "crash", "hard", "out", "timeout"]


def fly(sid):
    import warnings
    warnings.filterwarnings("ignore")
    from lander.env import FuelLander
    from lander.evaluate import get_factory, run_episode
    from lander.scenarios import SCENARIOS
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    policy = get_factory(SOURCE)(sc.public_dict())
    res = []
    for seed in range(N_SEEDS):
        r, _, traj = run_episode(env, policy, seed)
        res.append((r, traj[:, :7].copy()))
    env.close()
    return sid, res


def hazard_hit(sc, traj):
    """Name of the hazard polygon closest to the lander's last position (world frame)."""
    from lander.geometry import closest_point_convex
    from lander.params import LEG_DOWN
    p = traj[-1, :2] + np.array([sc.pad_center, sc.pad[2] + LEG_DOWN])
    best = min(sc.hazards, key=lambda h: closest_point_convex(np.array(h.poly, float), p)[1])
    return best.name


def main():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    from lander.scenarios import SCENARIOS
    from lander.plot import draw_map, plot_episode
    from lander.style import C, apply

    with Pool(min(8, len(SCENARIOS))) as pool:
        results = dict(pool.map(fly, list(SCENARIOS)))

    apply()
    color = {"success": C["blue"], "off_pad": C["orange"], "hazard": "#d03b3b", "crash": C["ink"],
             "hard": C["violet"], "out": C["ink2"], "timeout": C["green"]}
    fig, axs = plt.subplots(2, 5, figsize=(16, 5.0))
    lines = [f"# {NAME}: {N_SEEDS} training seeds (0..{N_SEEDS - 1}) per scenario", "",
             "| Scenario | " + " | ".join(OUTCOMES) + " | hazards hit | failing seeds |", "|---|" + "---|" * (len(OUTCOMES) + 2)]
    for ax, (sid, sc) in zip(axs.ravel(), SCENARIOS.items()):
        draw_map(ax, sc)
        counts = {o: 0 for o in OUTCOMES}
        hits, failing = {}, []
        for r, traj in results[sid]:
            o = r["outcome"]
            counts[o] = counts.get(o, 0) + 1
            xy = plot_episode(ax, sc, traj, color=color.get(o, C["ink"]), lw=0.7 if o == "success" else 1.0)
            if o != "success":
                failing.append(f"{r['seed']}:{o}")
                ax.plot(*xy[-1], "x", color=color.get(o, C["ink"]), ms=5, mew=1.5, zorder=5)
            if o == "hazard":
                h = hazard_hit(sc, traj)
                hits[h] = hits.get(h, 0) + 1
        ok = counts["success"]
        ax.set_title(f"{sid} {sc.name}: {ok}/{N_SEEDS} success", fontsize=9)
        ax.tick_params(labelsize=7)
        lines.append(f"| {sid} {sc.name} | " + " | ".join(str(counts[o]) for o in OUTCOMES)
                     + f" | {', '.join(f'{k} {v}' for k, v in hits.items()) or '-'} | "
                     + (", ".join(failing[:12]) + (" ..." if len(failing) > 12 else "") or "-") + " |")
    fig.legend(handles=[Line2D([], [], color=color[o], lw=1.5, label=o) for o in OUTCOMES], loc="lower center",
               ncol=len(OUTCOMES), bbox_to_anchor=(0.5, -0.01))
    fig.subplots_adjust(bottom=0.11, top=0.95, hspace=0.25, wspace=0.15)
    os.makedirs(os.path.join(ROOT, "figures"), exist_ok=True)
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(ROOT, "figures", f"q5_maps_{NAME}.{ext}"))
    with open(os.path.join(ROOT, "results", f"q5_maps_{NAME}.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))
    print(f"  -> figures/q5_maps_{NAME}.png / .pdf, results/q5_maps_{NAME}.md")


if __name__ == "__main__":
    main()
