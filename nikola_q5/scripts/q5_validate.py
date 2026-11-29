"""Question 5: validation and ablation runs of the hazard-aware cascade (submissions/hazard_cascade.py).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_validate.py <name> [HAZARD_CFG json] [--splits train,public] [--n 200]
                                  [--scenarios S01,S02 --fill <other name>]
Evaluates the policy with the given CONFIG overrides (none = the submitted configuration) on the training seeds
0..n-1 and/or the public seeds, in 8 processes with the seeds of every scenario split into chunks, and writes
results/q5_<name>_<split>.json in the format of `python -m lander.evaluate --out` (read by scripts/q5_table.py).
--scenarios runs only those scenarios; --fill copies the other scenarios' episodes from results/q5_<other>_<split>.json
(for options that do not change those scenarios' controller, e.g. the ones flown by the good-format controller).
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
SOURCE = os.path.join(ROOT, "submissions", "hazard_cascade.py")


def main():
    args = sys.argv[1:]
    splits, n = ["train", "public"], 200
    only, fill = None, None
    rest = []
    while args:
        a = args.pop(0)
        if a == "--splits":
            splits = args.pop(0).split(",")
        elif a == "--n":
            n = int(args.pop(0))
        elif a == "--scenarios":
            only = args.pop(0).split(",")
        elif a == "--fill":
            fill = args.pop(0)
        else:
            rest.append(a)
    name = rest[0]
    over = json.loads(rest[1]) if len(rest) > 1 else {}
    os.environ["HAZARD_CFG"] = json.dumps(over)          # inherited by the worker processes
    from lander.evaluate import _worker, summarize
    from lander.scenarios import SCENARIOS, PUBLIC_SEEDS
    for split in splits:
        seeds = list(range(n)) if split == "train" else list(PUBLIC_SEEDS)
        chunks = max(1, min(len(seeds) // 10, 4))
        sids = [sid for sid in SCENARIOS if only is None or sid in only]
        if only is not None:
            chunks = max(chunks, -(-8 // len(sids)))          # few scenarios: more chunks for the 8 processes
        jobs = [(SOURCE, sid, [int(s) for s in c]) for sid in sids for c in np.array_split(seeds, chunks)]
        t0 = time.time()
        with Pool(8) as pool:
            rows = [r for rs in pool.map(_worker, jobs) for r in rs]
        if fill is not None:                                   # the other scenarios' episodes, unchanged
            with open(os.path.join(ROOT, "results", f"q5_{fill}_{split}.json")) as f:
                rows += [r for r in json.load(f)["episodes"] if r["scenario"] not in sids and r["seed"] in seeds]
        summ = summarize(rows)
        summ["wall_s"] = time.time() - t0
        summ["config"] = over
        path = os.path.join(ROOT, "results", f"q5_{name}_{split}.json")
        with open(path, "w") as f:
            json.dump(dict(summary=summ, episodes=rows), f, indent=1, default=float)
        o = summ["overall"]
        print(f"{name} {split}: score {o['score']:.2f}, success {o['success']:.3f}, hazard {o['hazard']:.3f}, "
              f"{o['policy_ms']:.1f} ms/step, {summ['wall_s']:.0f} s  ->  {path}", flush=True)


if __name__ == "__main__":
    main()
