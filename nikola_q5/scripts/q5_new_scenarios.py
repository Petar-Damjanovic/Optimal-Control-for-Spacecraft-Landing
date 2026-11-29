"""Question 5: what the submitted controller does on scenarios it has never seen (for the report / video Q&A).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_new_scenarios.py [n_seeds]          (default 50 seeds per map, seeds 0..n-1)
The submission picks controller A or B from public map properties and applies per-map settings by scenario id
(hazard_cascade.SCENARIO_TUNED); a new map gets no per-map setting and the WDRO margins of all maps pooled. Three
families of unseen maps are flown with the submission exactly as submitted (make_policy):
  N01-N10  the ten maps under new ids: same geometry, wind and seeds, so the episodes pair one-to-one with the
           validation run (results/q5_v8s06_train.json) and isolate the effect of the per-map settings
  M01-M10  the ten maps mirrored left-right (terrain, pad, hazards, start, wind mean and shear): new geometry of the
           same difficulty
  X1-X3    new physics: the Plume map at g = -8 (the engine cannot hover any more), the Gusty Crater with gusts of
           std 1.6 m/s^2 (beyond every training map), the Spire Pass at g = -11.5 (heavy)
Writes results/q5_new_scenarios.json and prints one line per map (controller, score, failures, fuel).
"""
import collections
import json
import os
import sys
import time
from dataclasses import replace
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))


def variant(kind, sid):
    """The unseen scenario of family `kind` built from map `sid`."""
    from lander.scenarios import SCENARIOS, Hazard, W
    sc = SCENARIOS[sid]
    if kind == "N":                                  # same map, new id
        return replace(sc, sid="N" + sid[1:], name=sc.name + " (new id)")
    if kind == "M":                                  # mirror x -> W - x
        terrain = tuple((round(W - x, 3), y) for x, y in reversed(sc.terrain))
        pad = (round(W - sc.pad[1], 3), round(W - sc.pad[0], 3), sc.pad[2])
        hazards = tuple(Hazard(h.kind, tuple((round(W - x, 3), y) for x, y in reversed(h.poly)), h.name)
                        for h in sc.hazards)
        wind = replace(sc.wind, mean=-sc.wind.mean, shear=-sc.wind.shear)
        x0, y0, vx0, vy0 = sc.start
        return replace(sc, sid="M" + sid[1:], name=sc.name + " (mirrored)", terrain=terrain, pad=pad,
                       hazards=hazards, wind=wind, start=(round(W - x0, 3), y0, -vx0, vy0))
    if kind == "X":
        if sid == "S06":
            return replace(sc, sid="X1", name="Plume, g = -8", gravity=-8.0)
        if sid == "S03":
            return replace(sc, sid="X2", name="Gusty Crater, gust 1.6", wind=replace(sc.wind, gust_std=1.6))
        if sid == "S04":
            return replace(sc, sid="X3", name="Spire Pass, g = -11.5", gravity=-11.5)
    raise ValueError((kind, sid))


def worker(args):
    import warnings
    warnings.filterwarnings("ignore")
    os.environ["HAZARD_CFG"] = "{}"                  # the submission exactly as submitted
    from lander.env import FuelLander
    from lander.evaluate import run_episode
    from hazard_cascade import make_policy
    kind, sid, seeds = args
    sc = variant(kind, sid)
    env = FuelLander(sc)
    pol = make_policy(sc.public_dict())
    info = dict(controller="B" if type(pol).__name__ == "RobustLander" else "A")
    if info["controller"] == "A":
        info.update(coast=bool(pol.coast), replan_every=int(pol.replan_every), y_gate=round(float(pol.y_gate), 2),
                    wdro_samples=int(pol.drm.n_samples) if pol.drm is not None else 0,
                    gcs=pol.gcs is not None)
    else:
        info.update(cfg={k: v for k, v in pol.config.__dict__.items()})
    rows = []
    for s in seeds:
        r, _, _ = run_episode(env, pol, s)
        r["base"] = sid
        rows.append(r)
    env.close()
    return sc.sid, info, rows


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 50
    from lander.scenarios import SCENARIOS
    maps = [("N", s) for s in SCENARIOS] + [("M", s) for s in SCENARIOS] + [("X", "S06"), ("X", "S03"), ("X", "S04")]
    seeds = np.arange(n)
    jobs = [(k, s, [int(x) for x in c]) for k, s in maps for c in np.array_split(seeds, 2)]
    t0 = time.time()
    with Pool(8) as pool:
        out = pool.map(worker, jobs)
    infos, rows = {}, []
    for sid, info, rs in out:
        infos[sid] = info
        rows += rs
    with open(os.path.join(ROOT, "results", "q5_new_scenarios.json"), "w") as f:
        json.dump(dict(infos=infos, episodes=rows), f, indent=1, default=str)
    with open(os.path.join(ROOT, "results", "q5_v8s06_train.json")) as f:
        ref = {(r["scenario"], int(r["seed"])): r for r in json.load(f)["episodes"]}
    print(f"{len(rows)} episodes in {time.time() - t0:.0f} s; seeds 0-{n - 1}")
    print("map  base  ctrl  score  (submitted on the original map, same seeds)  failures  fuel/landing")
    by = collections.defaultdict(list)
    for r in rows:
        by[r["scenario"]].append(r)
    for sid in sorted(by, key=lambda s: (s[0] != "N", s[0] != "M", s)):
        rs = by[sid]
        base = rs[0]["base"]
        sc = np.mean([r["score"] for r in rs])
        orig = [ref[(base, r["seed"])]["score"] for r in rs if (base, r["seed"]) in ref]
        fails = collections.Counter(r["outcome"] for r in rs if r["outcome"] != "success")
        fuel = np.mean([r["fuel"] for r in rs if r["outcome"] == "success"] or [np.nan])
        line = f"{sid:4s} {base}  {infos[sid]['controller']}   {sc:6.1f}  ({np.mean(orig):6.1f})"
        if sid.startswith("N"):
            d = np.array([r["score"] - ref[(base, r["seed"])]["score"] for r in rs])
            line += f"  paired {d.mean():+5.2f} +- {d.std(ddof=1) / np.sqrt(len(d)):.2f}"
        print(f"{line}  {dict(fails)}  {fuel:.2f} s")
    for fam in "NMX":
        rs = [r for r in rows if r["scenario"].startswith(fam)]
        orig = [ref[(r["base"], r["seed"])]["score"] for r in rs if (r["base"], r["seed"]) in ref]
        print(f"family {fam}: mean {np.mean([r['score'] for r in rs]):.2f} over {len(rs)} episodes "
              f"(the submission on the original maps, same seeds: {np.mean(orig):.2f}); "
              f"failures {sum(r['outcome'] != 'success' for r in rs)}")
    print("controller settings per map:")
    for sid in sorted(infos):
        print(f"  {sid}: {infos[sid]}")


if __name__ == "__main__":
    main()
