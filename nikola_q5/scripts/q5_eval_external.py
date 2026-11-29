"""Evaluate a self-contained submission folder (submission.py + its own lander/ package) on training seeds,
writing per-episode rows in the format of scripts/tune_q5.py, so that scripts/q5_paired.py can compare it.

Run FROM INSIDE the submission folder (so that `lander` is that folder's package), inside the conda env:
    python <starter_kit>/scripts/q5_eval_external.py <name> [first_seed:last_seed]      (default 200:280)
Rows go to <starter_kit>/results/tune_q5_rows/<name>_<first>-<last>.json.
"""
import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

KIT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, os.getcwd())                      # the submission folder's own lander package, NOT the kit's


def main():
    name = sys.argv[1]
    a, b = map(int, (sys.argv[2] if len(sys.argv) > 2 else "200:280").split(":"))
    import lander
    from lander.evaluate import _worker
    from lander.scenarios import SCENARIOS
    print(f"lander package: {os.path.dirname(lander.__file__)}", flush=True)
    source = os.path.join(os.getcwd(), "submission.py")
    seeds = list(range(a, b))
    jobs = [(source, sid, [int(s) for s in c]) for sid in SCENARIOS for c in np.array_split(seeds, 4)]
    t0 = time.time()
    with Pool(8) as pool:
        rows = [r for rs in pool.map(_worker, jobs) for r in rs]
    per = {sid: np.mean([r["score"] for r in rows if r["scenario"] == sid]) for sid in SCENARIOS}
    fails = {}
    for r in rows:
        if r["outcome"] != "success":
            fails[r["outcome"]] = fails.get(r["outcome"], 0) + 1
    print(f"| {name} | {np.mean([r['score'] for r in rows]):.1f} | {100 * np.mean([r['outcome'] == 'success' for r in rows]):.0f}% | "
          + " | ".join(f"{per[s]:.0f}" for s in SCENARIOS) + f" | {fails} | "
          f"{np.mean([r['policy_ms'] for r in rows]):.1f} ms/step | {time.time() - t0:.0f} s |", flush=True)
    out = os.path.join(KIT, "results", "tune_q5_rows", f"{name}_{a}-{b - 1}.json")
    with open(out, "w") as f:
        json.dump(rows, f)
    print("->", out)


if __name__ == "__main__":
    main()
