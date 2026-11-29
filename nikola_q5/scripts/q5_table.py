"""Question 5: per-scenario validation and ablation tables from the evaluation results.

First produce the result files (from the starter_kit folder, inside the conda env):
    python scripts/q5_validate.py hazard                       # the submitted controller, training + public seeds
    python scripts/q5_validate.py abl_norobust '{"robust": null}' --splits train      # etc., see ABLATIONS
  (baselines: python -m lander.evaluate --policy <source> --split train --n 200 --processes 8
                                        --out results/q5_<name>_train.json, and --split public)
then
    python scripts/q5_table.py
Prints the tables and saves them to results/q5_validation.md.
"""
import json
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.scenarios import SCENARIOS      # noqa: E402

POLICIES = [("hazard", "GCS + WDRO cascade (submitted)"),
            ("hazardv2", "GCS + WDRO, before the robustness fixes"), ("hazardv1", "SCP cascade (first version)"),
            ("tuned", "Tuned cascade (hazard-blind)"), ("q4cascade", "Q4 cascade"), ("heuristic", "Heuristic"),
            ("ppo", "PPO")]
# one core component removed at a time (scripts/q5_validate.py with the CONFIG override in the comment)
ABLATIONS = [("hazard", "submitted"),
             ("abl_norobust", "no robust tightening"),          # {"robust": null}
             ("abl_margin", "fixed 0.2 m margin instead of WDRO"),  # {"robust": null, "margin": 0.2}
             ("abl_scp", "SCP instead of GCS"),                 # {"guidance": "scp"}
             ("abl_nocap", "no lateral-speed cap"),             # {"cone_vx": null}
             ("abl_nofix", "no robustness fixes"),              # {"free_t": 0.0, "thrust_proj": false, ...}
             ("tuned", "no hazard avoidance")]
FOCUS = "hazard"                                  # the policy whose outcome breakdown is printed
OUTCOMES = ["success", "off_pad", "hazard", "crash", "hard", "out", "timeout"]
LINES = []


def out(text=""):
    print(text)
    LINES.append(text)


def load(name, split):
    path = os.path.join(ROOT, "results", f"q5_{name}_{split}.json")
    if not os.path.exists(path):
        return None
    with open(path) as f:
        return json.load(f)["episodes"]


def mean_table(data, names, label):
    keys = [k for k, _ in names if data.get(k) is not None]
    n = len(data[keys[0]]) // len(SCENARIOS)
    out(f"## Mean score per scenario, {label} ({n} per scenario)")
    out()
    out("| Scenario | " + " | ".join(dict(names)[k] for k in keys) + " |")
    out("|---|" + "---|" * len(keys))
    for sid, sc in SCENARIOS.items():
        cells = [f"{np.mean([r['score'] for r in data[k] if r['scenario'] == sid]):.1f}" for k in keys]
        out(f"| {sid} {sc.name} | " + " | ".join(cells) + " |")
    out("| **overall** | " + " | ".join(f"**{np.mean([r['score'] for r in data[k]]):.1f}**" for k in keys) + " |")
    out()


def ablation_table(data, label):
    keys = [k for k, _ in ABLATIONS if data.get(k) is not None]
    if len(keys) < 2:
        return
    n = len(data[keys[0]]) // len(SCENARIOS)
    out(f"## Ablation, {label} ({n} per scenario): mean score / hazard-collision rate")
    out()
    out("| Scenario | " + " | ".join(dict(ABLATIONS)[k] for k in keys) + " |")
    out("|---|" + "---|" * len(keys))
    for sid in list(SCENARIOS) + ["all"]:
        cells = []
        for k in keys:
            rs = [r for r in data[k] if sid == "all" or r["scenario"] == sid]
            cells.append(f"{np.mean([r['score'] for r in rs]):.1f} / {100 * np.mean([r['outcome'] == 'hazard' for r in rs]):.0f}%")
        out(f"| {'**all**' if sid == 'all' else sid} | " + " | ".join(cells) + " |")
    out()
    base = data[keys[0]]
    idx = {(r["scenario"], r["seed"]): r["score"] for r in base}
    out("Paired difference to the submitted controller (same scenario and seed), mean +- standard error:")
    for k in keys[1:]:
        d = np.array([r["score"] - idx[(r["scenario"], r["seed"])] for r in data[k] if (r["scenario"], r["seed"]) in idx])
        out(f"- {dict(ABLATIONS)[k]}: {d.mean():+.2f} +- {d.std(ddof=1) / np.sqrt(len(d)):.2f} ({len(d)} episodes)")
    out()


def breakdown(rows, label):
    out(f"## {dict(POLICIES)[FOCUS]}, outcome breakdown, {label}")
    out()
    out("| Scenario | score | " + " | ".join(OUTCOMES) + " | fuel (successes) | ms/step (mean / worst episode) |")
    out("|---|---|" + "---|" * len(OUTCOMES) + "---|---|")
    for sid, sc in SCENARIOS.items():
        rs = [r for r in rows if r["scenario"] == sid]
        succ = [r for r in rs if r["outcome"] == "success"]
        frac = [f"{100 * np.mean([r['outcome'] == o for r in rs]):.0f}%" for o in OUTCOMES]
        fuel = f"{np.mean([r['fuel'] for r in succ]):.2f} s" if succ else "-"
        ms = [r["policy_ms"] for r in rs]
        out(f"| {sid} | {np.mean([r['score'] for r in rs]):.1f} | " + " | ".join(frac)
            + f" | {fuel} | {np.mean(ms):.2f} / {np.max(ms):.2f} |")
    allms = [r["policy_ms"] for r in rows]
    out(f"| **all** | **{np.mean([r['score'] for r in rows]):.1f}** | "
        + " | ".join(f"{100 * np.mean([r['outcome'] == o for r in rows]):.0f}%" for o in OUTCOMES)
        + f" | {np.mean([r['fuel'] for r in rows if r['outcome'] == 'success']):.2f} s | "
          f"{np.mean(allms):.2f} / {np.max(allms):.2f} |")
    out()


def main():
    for split, label in (("train", "training seeds"), ("public", "public leaderboard seeds 1000-1009")):
        names = POLICIES + [a for a in ABLATIONS if a[0] not in dict(POLICIES)]
        data = {k: load(k, split) for k, _ in names}
        if not any(v is not None for v in data.values()):
            continue
        mean_table(data, POLICIES, label)
        ablation_table(data, label)
        if data.get(FOCUS) is not None:
            breakdown(data[FOCUS], label)
    with open(os.path.join(ROOT, "results", "q5_validation.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")
    print("  -> results/q5_validation.md")


if __name__ == "__main__":
    main()
