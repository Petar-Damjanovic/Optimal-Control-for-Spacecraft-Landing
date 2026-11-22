"""Replay a recorded Q5 failure and plot planned versus flown trajectories.

python plot_q5.py --run results/q5/train_full.json
"""
import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from lander.env import FuelLander
from lander.evaluate import get_factory, run_episode
from lander.plot import draw_map
from lander.scenarios import SCENARIOS
from lander.style import C, apply
from run_q5 import SOURCES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=Path("results/q5/train_full.json"))
    parser.add_argument("--scenario", default=None)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--output", type=Path, default=Path("figures/q5"))
    args = parser.parse_args()
    data = json.loads(args.run.read_text())
    hashes = data.get("source_sha256")
    if hashes is None:
        manifest = args.run.with_name("public_package_manifest.json")
        if not manifest.is_file():
            raise RuntimeError("The public run needs its package manifest for source verification")
        files = json.loads(manifest.read_text())["files"]
        hashes = {path: files[path] for path in ("submission.py", "lander/challenge.py")}
    for path, value in hashes.items():
        if hashlib.sha256(Path(path).read_bytes()).hexdigest() != value:
            raise RuntimeError("The policy differs from this saved run; use the matching version")
    candidates = [r for r in data["episodes"] if r["outcome"] != "success"
                  and (args.scenario is None or r["scenario"] == args.scenario)
                  and (args.seed is None or r["seed"] == args.seed)]
    if not candidates:
        raise ValueError("No matching failure in the supplied run")
    reference = min(candidates, key=lambda r: r["score"])
    scenario = SCENARIOS[reference["scenario"]]
    policy = get_factory(SOURCES[data.get("variant", "full")])(scenario.public_dict())
    env = FuelLander(scenario)
    row, _, trajectory = run_episode(env, policy, reference["seed"])
    env.close()
    if row["outcome"] != reference["outcome"]:
        raise RuntimeError(f"Replay outcome differs: {row['outcome']} versus {reference['outcome']}")
    args.output.mkdir(parents=True, exist_ok=True)
    apply()
    plt.rcParams.update({"font.size": 9, "legend.fontsize": 8})
    fig, ax = plt.subplots(figsize=(6.3, 4.3), layout="constrained")
    draw_map(ax, scenario, frame="pad")
    plans = policy.log["plans"]
    if plans:
        first = plans[0]["p"]
        ax.plot(first[:, 0], first[:, 1], "--", color=C["blue"], lw=1.2, label="Initial SOCP plan")
        for k, plan in enumerate(plans[1:]):
            ax.plot(plan["p"][:, 0], plan["p"][:, 1], color=C["ink2"], alpha=0.3, lw=0.7,
                    label="Replanned references" if k == 0 else None)
    ax.plot(trajectory[:, 0], trajectory[:, 1], color=C["orange"], lw=1.7, label="Actual flight")
    ax.scatter(*trajectory[0, :2], color=C["aqua"], marker="o", s=20, label="Start")
    ax.scatter(*trajectory[-1, :2], color=C["red"], marker="x", s=40, label="Last recorded state")
    ax.set(xlabel="Horizontal position relative to pad (m)", ylabel="Height above resting level (m)",
           title=f"{scenario.sid}, seed {row['seed']}: {row['outcome']} ({data.get('variant', 'full')})")
    ax.legend(loc="best")
    stem = f"failure_{scenario.sid}_{row['seed']}_{data.get('variant', 'full')}"
    fig.savefig(args.output / f"{stem}.pdf")
    fig.savefig(args.output / f"{stem}.png")
    plt.close(fig)
    arrays = {"actual": trajectory}
    arrays.update({f"plan_{i:03d}": p["p"] for i, p in enumerate(plans)})
    np.savez_compressed(args.output / f"{stem}.npz", **arrays)
    detail = dict(reference_episode=reference, replay_episode=row,
                  accepted_plans=len(plans), solves=policy.log["n_solves"],
                  rejected_candidates=policy.log["plan_rejections"],
                  maximum_recorded_tracking_error_m=max(policy.log["track_err"], default=0),
                  maximum_abs_tilt_rad=float(abs(trajectory[:, 4]).max()),
                  note="The plotted trajectory is an independent replay. Contact and physics values may differ slightly from the recorded episode; both outcomes matched. Plans end at the approach gate.")
    (args.output / f"{stem}.json").write_text(json.dumps(detail, indent=2) + "\n")
    print(f"Saved {args.output / stem}; outcome {row['outcome']}, {len(plans)} plans, "
          f"fuel left {row['fuel_left']:.3f} kg")


if __name__ == "__main__":
    main()
