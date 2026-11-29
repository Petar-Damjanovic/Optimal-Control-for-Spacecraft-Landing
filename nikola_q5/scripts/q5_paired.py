"""Paired comparison of tuning variants on the episodes they share (results/tune_q5_rows/*.json, written by
scripts/tune_q5.py). The episodes of the same (scenario, seed) start from the same state with the same wind, so the
paired difference removes the between-episode variance; its standard error says whether a difference is real.

    python scripts/q5_paired.py base_variant other_variant [other ...]     (file tags without the seed range)
"""
import glob
import json
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DIR = os.path.join(ROOT, "results", "tune_q5_rows")


def load(tag):
    """All episodes of a variant, merged over its files (a later file overrides an episode of an earlier one)."""
    eps = {}
    for path in sorted(glob.glob(os.path.join(DIR, f"{tag}_*-*.json")), key=os.path.getmtime):
        rest = os.path.basename(path)[len(tag) + 1:-5]
        if not rest.replace("-", "").isdigit():                # another variant whose tag starts with this one
            continue
        with open(path) as f:
            for r in json.load(f):
                eps[(r["scenario"], r["seed"])] = r
    return eps


def main():
    base, others = sys.argv[1], sys.argv[2:]
    A = load(base)
    print(f"base {base}: {len(A)} episodes")
    print("| variant | paired episodes | base score | variant score | difference +- s.e. | hazards base -> variant |"
          " failures base -> variant |")
    print("|---|---|---|---|---|---|---|")
    for o in others:
        B = load(o)
        keys = sorted(set(A) & set(B))
        if not keys:
            print(f"| {o} | 0 | | | | | |")
            continue
        a = np.array([A[k]["score"] for k in keys])
        b = np.array([B[k]["score"] for k in keys])
        d = b - a
        hz = lambda E: sum(E[k]["outcome"] == "hazard" for k in keys)
        fl = lambda E: sum(E[k]["outcome"] != "success" for k in keys)
        print(f"| {o} | {len(keys)} | {a.mean():.1f} | {b.mean():.1f} | {d.mean():+.2f} +- {d.std(ddof=1) / np.sqrt(len(d)):.2f}"
              f" | {hz(A)} -> {hz(B)} | {fl(A)} -> {fl(B)} |")


if __name__ == "__main__":
    main()
