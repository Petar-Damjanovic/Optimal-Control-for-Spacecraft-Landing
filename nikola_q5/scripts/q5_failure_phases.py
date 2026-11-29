"""Question 5.3: in which flight phase do the failures happen?

Run from the starter_kit folder, inside the conda env (after scripts/q5_validate.py):
    python scripts/q5_failure_phases.py [name] [split]        (default: hazard train)
Re-flies every failed episode of results/q5_<name>_<split>.json with the configuration stored in that file and
reports the phase at the end of the episode (POWERED: following a guidance plan, TERMINAL: the vertical descent
below the gate) and the state at the terminal switch. Writes results/q5_failure_phases_<name>_<split>.md.
"""
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))


def fly(args):
    sid, seed, cfg = args
    import warnings
    warnings.filterwarnings("ignore")
    os.environ["HAZARD_CFG"] = json.dumps(cfg)
    from lander.env import FuelLander
    from lander.scenarios import SCENARIOS
    from hazard_cascade import make_policy
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    pol = make_policy(sc.public_dict())
    obs, info = env.reset(seed=seed)
    pol.reset()
    switch, phase = None, None
    for k in range(sc.max_steps + 5):
        a = pol.act(obs, info)
        s = np.asarray(info["state"], float)
        if pol.phase == "TERMINAL" and switch is None:
            switch = dict(t=info["t"], x=s[0], y=s[1] - pol.y_gate, vx=s[2], vy=s[3])
        phase = pol.phase
        obs, r, term, trunc, info = env.step(a)
        if term or trunc:
            break
    env.close()
    return dict(sid=sid, seed=seed, outcome=info["outcome"] or "timeout", phase=phase, switch=switch,
                plan_mode=None if pol.plan is None else pol.plan.get("mode"))


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "hazard"
    split = sys.argv[2] if len(sys.argv) > 2 else "train"
    with open(os.path.join(ROOT, "results", f"q5_{name}_{split}.json")) as f:
        d = json.load(f)
    cfg = d["summary"].get("config", {})
    bad = [(r["scenario"], r["seed"], cfg) for r in d["episodes"] if r["outcome"] != "success"]
    with Pool(8) as pool:
        res = pool.map(fly, bad)
    recorded = {(r["scenario"], r["seed"]): r["outcome"] for r in d["episodes"]}
    lines = [f"# Failure phases, {name}, {split} seeds ({len(bad)} failed episodes)", "",
             "| scenario | seed | outcome | replayed | phase at the end | terminal switch: t, x, height above gate, v_x, v_y |",
             "|---|---|---|---|---|---|"]
    for r in res:
        sw = r["switch"]
        sws = (f"{sw['t']:.2f} s, {sw['x']:+.2f} m, {sw['y']:+.2f} m, {sw['vx']:+.2f} m/s, {sw['vy']:+.2f} m/s"
               if sw else "-")
        lines.append(f"| {r['sid']} | {r['seed']} | {recorded[(r['sid'], r['seed'])]} | {r['outcome']} | {r['phase']} | {sws} |")
    lines.append("")
    same = [r for r in res if r["outcome"] == recorded[(r["sid"], r["seed"])]]
    lines.append(f"{len(same)} of {len(res)} failures replay identically.")
    for o in ("hazard", "crash", "hard", "out", "off_pad", "timeout"):
        rs = [r for r in same if r["outcome"] == o]
        if rs:
            term = sum(r["phase"] in ("TERMINAL", "TOUCHDOWN") for r in rs)
            fast = sum(r["switch"] is not None and abs(r["switch"]["vx"]) > 0.5 for r in rs)
            lines.append(f"- {o}: {len(rs)} episodes, {term} in the terminal descent or at touchdown, {len(rs) - term} "
                         f"while following a plan; {fast} started the terminal descent with |v_x| > 0.5 m/s")
    text = "\n".join(lines) + "\n"
    print(text)
    with open(os.path.join(ROOT, "results", f"q5_failure_phases_{name}_{split}.md"), "w", encoding="utf-8") as f:
        f.write(text)


if __name__ == "__main__":
    main()
