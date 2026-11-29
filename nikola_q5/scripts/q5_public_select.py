"""Question 5, public leaderboard only: pick the best setting per scenario from the public-seed screen
(scripts/q5_public_tune.py), optionally after trying combinations of each scenario's best single changes.

    python scripts/q5_public_select.py              table + PUBLIC_TUNED (single variants and combinations run so far)
    python scripts/q5_public_select.py --combos     first fly the combinations of each scenario's top 3 improvements
Writes results/q5_public_tuned.json ({sid: overrides}) and results/q5_public_select.md.
"""
import glob
import itertools
import json
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from q5_public_tune import VARIANTS, SEEDS   # noqa: E402

DIR = os.path.join(ROOT, "results", "tune_q5_rows")
COMBOS = os.path.join(ROOT, "results", "q5_public_combos.json")
SIDS = [f"S{i:02d}" for i in range(1, 11)]
ROBUST = {sid: ("good" if sid in ("S05", "S07", "S08") else "ours") for sid in SIDS}   # the submitted switch


def overrides():
    over = dict(VARIANTS)
    if os.path.exists(COMBOS):
        over.update(json.load(open(COMBOS)))
    return over


def scores():
    """{variant: {sid: (mean score, failures)}} over complete sets of the 10 public seeds."""
    out = {}
    for path in glob.glob(os.path.join(DIR, "pub*-*_1000-1009.json")):
        tag = os.path.basename(path)[:-len("_1000-1009.json")]
        name = tag.split("-", 1)[1] if tag.startswith("pub-") else tag[len("pubc-"):]
        for r in json.load(open(path)):
            out.setdefault(name, {}).setdefault(r["scenario"], []).append(r)
    return {n: {s: (float(np.mean([r["score"] for r in rs])), sum(r["outcome"] != "success" for r in rs))
                for s, rs in per.items() if len(rs) == len(SEEDS)} for n, per in out.items()}


def merge(a, b):
    m = dict(a, **{k: v for k, v in b.items() if k != "good_cfg"})
    if "good_cfg" in a or "good_cfg" in b:
        m["good_cfg"] = dict(a.get("good_cfg") or {}, **(b.get("good_cfg") or {}))
    return m


def run_combos(S):
    from tune_q5 import run
    reg = json.load(open(COMBOS)) if os.path.exists(COMBOS) else {}
    for sid in SIDS:
        best_single = max((v[sid][0], n) for n, v in S.items() if sid in v and n.split("-")[0] in ("ours", "good"))[1]
        for fam in (best_single.split("-")[0],):            # combine within the family that already wins there
            if sid not in S.get(fam, {}):
                continue
            base = S[fam][sid][0]
            better = sorted((v[sid][0], n) for n, v in S.items()
                            if n.startswith(fam + "-") and sid in v and v[sid][0] > base + 1e-9)
            top = [n for _, n in better[::-1][:3]]
            for k in (2, 3):
                for combo in itertools.combinations(top, k):
                    name = f"{sid}-" + "_".join(combo)            # "_": the file tag keeps it as it is
                    over = VARIANTS[combo[0]]
                    for c in combo[1:]:
                        over = merge(over, VARIANTS[c])
                    reg[name] = over
                    json.dump(reg, open(COMBOS, "w"), indent=1)
                    if name not in S:
                        run(f"pubc-{name}", over, SEEDS, [sid])


def main():
    S = scores()
    if "--combos" in sys.argv:
        run_combos(S)
        S = scores()
    over = overrides()
    lines = ["Per-scenario choice on the public seeds 1000-1009 (mean score over the 10 seeds; failures in brackets).", "",
             "| scenario | submitted (robust) | best on public | its score | top 5 |", "|---|---|---|---|---|"]
    tuned, total_robust, total_best = {}, [], []
    for sid in SIDS:
        cand = sorted(((v[sid][0], n) for n, v in S.items() if sid in v and n in over
                       and (not n.startswith("S") or n.startswith(sid + "-"))), reverse=True)
        rb = S[ROBUST[sid]][sid]
        best_score, best = cand[0]
        if best_score <= rb[0] + 1e-9:            # no strict gain: keep the submitted choice
            best, best_score = ROBUST[sid], rb[0]
        tuned[sid] = over[best]
        total_robust.append(rb[0])
        total_best.append(best_score)
        top = ", ".join(f"{n} {s:.1f} ({S[n][sid][1]})" for s, n in cand[:5])
        lines.append(f"| {sid} | {ROBUST[sid]} {rb[0]:.1f} ({rb[1]}) | {best} | {best_score:.1f} ({S[best][sid][1]}) | {top} |")
    lines += ["", f"Public score: submitted {np.mean(total_robust):.2f} -> per-scenario best {np.mean(total_best):.2f}"]
    text = "\n".join(lines)
    print(text)
    print(json.dumps(tuned, indent=1))
    with open(os.path.join(ROOT, "results", "q5_public_select.md"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    with open(os.path.join(ROOT, "results", "q5_public_tuned.json"), "w") as f:
        json.dump(tuned, f, indent=1)


if __name__ == "__main__":
    main()
