"""Screen variants of submissions/cascade_tuned.py on held-out seeds (not the official B2 seeds 5000-5099).

Run from the starter_kit folder, inside the conda env:
    conda run --no-capture-output -n env python scripts/tune_b2.py [variant ...]
Each variant is a dict of overrides of CONFIG in submissions/cascade_tuned.py. Results are appended to
results/tune_b2.md.
"""
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.evaluate import evaluate                      # noqa: E402
from lander.scenarios import B2_CONDITIONS                # noqa: E402

SOURCE = os.path.join(ROOT, "submissions", "cascade_tuned.py")
TUNE_SEEDS = range(7000, 7040)
Q4 = dict(y_gate=1.0, v_gate=1.2, tgo_margin=1.1, derate=0.9, replan_every=25, allow_off=False, wind_ff=False,
          term_brake=0.0, v_td=1.2, y_gate_light=None, v_gate_light=None, brake_margin=0.0)
BEST2 = dict(term_brake=2.5, v_td=1.0)
VARIANTS = {
    # round 1 (a lower / faster gate saves fuel but tips the lander over: rejected)
    "q4":            {},
    "gate0.5/1.5":   dict(y_gate=0.5, v_gate=1.5),
    "gate0.3/1.5":   dict(y_gate=0.3, v_gate=1.5),
    "gate0.5/1.8":   dict(y_gate=0.5, v_gate=1.8),
    "gate+margin1":  dict(y_gate=0.5, v_gate=1.5, tgo_margin=1.0),
    "gate+off":      dict(y_gate=0.5, v_gate=1.5, allow_off=True),
    "gate+derate95": dict(y_gate=0.5, v_gate=1.5, derate=0.95),
    "gate+replan12": dict(y_gate=0.5, v_gate=1.5, replan_every=12),
    "gate+wind":     dict(y_gate=0.5, v_gate=1.5, wind_ff=True),
    # round 2: keep the Q4 gate, change one thing at a time
    "brake2.5":      dict(term_brake=2.5),
    "brake3.5":      dict(term_brake=3.5),
    "brake2.5/vtd1": dict(term_brake=2.5, v_td=1.0),
    "margin1":       dict(tgo_margin=1.0),
    "derate95":      dict(derate=0.95),
    "replan12":      dict(replan_every=12),
    "wind":          dict(wind_ff=True),
    "vgate1.5":      dict(v_gate=1.5),
    # round 3: combine the round-2 winner (braking descent) with wind cancelling (windy conditions only),
    # a faster light-gravity gate, gentler or softer braking, and a slightly lower gate
    "b+wind":            dict(BEST2, wind_ff=True),
    "b+wind+light1.5/1.2": dict(BEST2, wind_ff=True, y_gate_light=1.5, v_gate_light=1.2),
    "b+wind+light1.0/1.2": dict(BEST2, wind_ff=True, y_gate_light=1.0, v_gate_light=1.2),
    "b2.0+wind":         dict(BEST2, term_brake=2.0, wind_ff=True),
    "b+vtd0.8+wind":     dict(BEST2, v_td=0.8, wind_ff=True),
    "b+gate0.8+wind":    dict(BEST2, y_gate=0.8, wind_ff=True),
    # round 4: on the official seeds the late braking crashed a few heavy-gravity landings (little thrust reserve);
    # brake late only with at least 2x the braking deceleration in reserve (validated on fresh seeds 8000-8099)
    "final":             dict(BEST2, term_brake=2.0, wind_ff=True, brake_margin=2.0),
}


def run(name, over, seeds=TUNE_SEEDS):
    cfg = dict(Q4, **over)
    os.environ["CASCADE_TUNED"] = json.dumps(cfg)
    t0 = time.perf_counter()
    rows = evaluate(SOURCE, seeds, list(B2_CONDITIONS), processes=5)
    wall = time.perf_counter() - t0
    succ = [r for r in rows if r["outcome"] == "success"]
    per = {c: np.mean([r["score"] for r in rows if r["scenario"] == c]) for c in B2_CONDITIONS}
    fails = {}
    for r in rows:
        if r["outcome"] != "success":
            fails[r["outcome"]] = fails.get(r["outcome"], 0) + 1
    line = (f"| {name} | {np.mean([r['score'] for r in rows]):.2f} | {100 * len(succ) / len(rows):.1f}% | "
            f"{np.mean([r['fuel'] for r in succ]):.2f} | {np.mean([abs(r['vy_td']) for r in succ]):.2f} | "
            + " | ".join(f"{per[c]:.1f}" for c in B2_CONDITIONS)
            + f" | {', '.join(f'{k} {v}' for k, v in fails.items()) or '-'} | "
            f"{np.mean([r['policy_ms'] for r in rows]):.2f} | {wall:.0f} s |")
    print(line, flush=True)
    return line


def main():
    names = sys.argv[1:] or list(VARIANTS)
    head = ("| variant | score | success | fuel (s) | td speed | " + " | ".join(B2_CONDITIONS)
            + " | failures | ms/step | wall |")
    sep = "|---" * (len(B2_CONDITIONS) + 8) + "|"
    print(f"{len(list(TUNE_SEEDS))} tuning seeds per condition", flush=True)
    print(head)
    print(sep, flush=True)
    lines = [run(n, VARIANTS[n]) for n in names]
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    with open(os.path.join(ROOT, "results", "tune_b2.md"), "a", encoding="utf-8") as f:
        f.write("\n".join([head, sep] + lines) + "\n\n")


if __name__ == "__main__":
    main()
