"""Question 5.2: collect the tracking-error samples xi = r_flown - r_plan used by the Wasserstein DRO margins.

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_collect_errors.py [first_seed:last_seed] [HAZARD_CFG json]
                                       (default 300:340, disjoint from the tuning seeds 200-259 and the validation
                                        seeds 0-199; default configuration: GCS guidance without robust margins)
Flies the hazard-aware cascade WITHOUT robust margins (the nominal closed loop) and records, at every control step
of the powered phase, the deviation of the centre of mass from the plan's reference at that time. Only samples taken
while the plan is fresh (at most one replanning period old) are kept: the guidance is re-solved every 0.5 s from the
measured state, so this is the error the margins of a plan have to absorb. Samples taken while the controller keeps
flying a stale plan because its replans failed are reported but not used (a margin cannot fix a lost plan).
Writes submissions/wdro_errors.npz (one array of 2-D samples per scenario, subsampled to at most 4000).
"""
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))
MAX_KEEP = 4000
CFG = dict(robust=None, guidance="gcs")


def collect(args):
    sid, seeds, cfg = args
    import warnings
    warnings.filterwarnings("ignore")
    os.environ["HAZARD_CFG"] = json.dumps(cfg)
    from lander.env import FuelLander
    from lander.scenarios import SCENARIOS
    from hazard_cascade import make_policy
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    pol = make_policy(sc.public_dict())
    rows, outcomes = [], []
    for e, seed in enumerate(seeds):
        obs, info = env.reset(seed=seed)
        pol.reset()
        for k in range(sc.max_steps + 5):
            a = pol.act(obs, info)
            s = np.asarray(info["state"], float)
            if pol.phase == "POWERED" and pol.plan is not None:
                xi = s[:2] - pol._reference(s)[1]
                rows.append((xi[0], xi[1], e, pol.k_since <= pol.replan_every))
            obs, r, term, trunc, info = env.step(a)
            if term or trunc:
                break
        outcomes.append(info["outcome"] or "timeout")
    env.close()
    return sid, np.array(rows), outcomes


def main():
    a, b = map(int, (sys.argv[1] if len(sys.argv) > 1 else "300:340").split(":"))
    cfg = dict(CFG, **(json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}))
    from lander.scenarios import SCENARIOS
    with Pool(8) as pool:
        res = pool.map(collect, [(sid, list(range(a, b)), cfg) for sid in SCENARIOS])
    rng = np.random.default_rng(0)
    out = {}
    print(f"seeds {a}-{b - 1}, configuration {cfg}: tracking error xi = r_flown - r_plan in the powered phase")
    print("scenario  fresh  stale | fresh: mean x/y (m)   std x/y (m)   95% |x|  95% |y|  max |xi| | all: 95% |x|  max |xi|"
          " | success")
    for sid, R, outcomes in res:
        fresh = R[R[:, 3] > 0.5]
        E, A = fresh[:, :2], R[:, :2]
        keep = E if len(E) <= MAX_KEEP else E[rng.choice(len(E), MAX_KEEP, replace=False)]
        out[sid] = keep.astype(np.float32)
        print(f"{sid:8s} {len(E):6d} {len(R) - len(E):6d} |   {E[:, 0].mean():+.3f} {E[:, 1].mean():+.3f}     "
              f"{E[:, 0].std():.3f} {E[:, 1].std():.3f}    {np.quantile(np.abs(E[:, 0]), 0.95):.3f}    "
              f"{np.quantile(np.abs(E[:, 1]), 0.95):.3f}    {np.linalg.norm(E, axis=1).max():.2f}   |"
              f"   {np.quantile(np.abs(A[:, 0]), 0.95):.3f}     {np.linalg.norm(A, axis=1).max():.2f}   |"
              f"  {np.mean([o == 'success' for o in outcomes]):.2f}")
    path = os.path.join(ROOT, "submissions", "wdro_errors.npz")
    np.savez_compressed(path, **out)
    print(f"  -> {path}")


if __name__ == "__main__":
    main()
