"""Question 5.3: ablation table of the submitted controller (v8) on training seeds 0-199, for the report.

Run from the starter_kit folder, inside the conda env (after the runs of results/q5_abl8_*_train.json):
    python scripts/q5_ablation_table.py
Prints per variant and scenario the mean score and the hazard-collision rate, the paired difference to the
submitted controller (same scenario and seed, mean +- standard error) and the failure counts, then the LaTeX table
body used in report_Q5/q5_section.tex. A cell is "=" when the variant does not change that scenario's controller.
"""
import json
import os

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
BASE = "v8s06"                                       # the submitted controller (v8)
VARIANTS = [                                         # (file name, column title, scenarios it changes)
    ("abl8_nohaz", "no hazard avoid.", None),
    ("abl8_norobust", "no robust tight.", None),
    ("abl8_nompc", "no descent MPC", "S01,S02,S03,S04,S06,S09,S10"),
    ("abl8_nobarrier", "no barrier", "S01,S02,S03,S04,S06,S09,S10"),
    ("abl8_scp", "SCP, no GCS", "S01,S02,S03,S04,S06,S09,S10"),
    ("abl8_nocap", "no speed cap", "S01,S02,S03,S04,S06,S09,S10"),
    ("abl8_nowind", "no wind in plan", "S01,S02,S03,S04,S06,S09,S10"),
    ("abl8_noswitch", "A everywhere", "S05,S07,S08"),
]


def load(name):
    with open(os.path.join(ROOT, "results", f"q5_{name}_train.json")) as f:
        rows = json.load(f)["episodes"]
    return {(r["scenario"], int(r["seed"])): r for r in rows}


def main():
    base = load(BASE)
    sids = sorted({k[0] for k in base})
    cols = [("submitted", base, None)]
    for name, title, only in VARIANTS:
        if os.path.exists(os.path.join(ROOT, "results", f"q5_{name}_train.json")):
            cols.append((title, load(name), None if only is None else only.split(",")))
        else:
            print(f"(missing: {name})")
    print("scenario | " + " | ".join(t for t, _, _ in cols))
    table = {}
    for sid in sids:
        cells = []
        for title, d, only in cols:
            rs = [d[(sid, s)] for s in range(200) if (sid, s) in d]
            score = np.mean([r["score"] for r in rs])
            haz = np.mean([r["outcome"] == "hazard" for r in rs]) * 100
            same = only is not None and sid not in only
            table[(sid, title)] = (score, haz, same)
            cells.append(f"{score:6.1f}/{haz:4.1f}" + ("=" if same else " "))
        print(f"{sid} | " + " | ".join(cells))
    print()
    for title, d, only in cols[1:]:
        keys = [k for k in base if k in d]
        diff = np.array([d[k]["score"] - base[k]["score"] for k in keys])
        fails = sum(d[k]["outcome"] != "success" for k in keys)
        haz = sum(d[k]["outcome"] == "hazard" for k in keys)
        kinds = {}
        for k in keys:
            if d[k]["outcome"] != "success":
                kinds[d[k]["outcome"]] = kinds.get(d[k]["outcome"], 0) + 1
        print(f"{title:18s} mean {np.mean([d[k]['score'] for k in keys]):6.2f}  paired diff {diff.mean():+6.2f} +- "
              f"{diff.std(ddof=1) / np.sqrt(len(diff)):.2f}  failures {fails} (hazard {haz}) {kinds}")
    b_f = sum(r["outcome"] != "success" for r in base.values())
    print(f"submitted          mean {np.mean([r['score'] for r in base.values()]):6.2f}  failures {b_f}")

    # LaTeX body: one row per variant: per-scenario score (hazard rate in % as a superscript when nonzero, "=" when
    # the variant does not change that scenario), mean, hazard rate, paired difference to the submitted controller
    print("\n% ---- LaTeX rows ----")
    names = {"submitted": "Submitted", "no hazard avoid.": "No hazard avoid.",
             "no robust tight.": "No robust margins", "no descent MPC": "No descent MPC",
             "no barrier": "No barrier", "SCP, no GCS": "SCP, not GCS",
             "no speed cap": "No speed cap", "no wind in plan": "No wind in plan",
             "A everywhere": "A on all maps"}
    print("Variant & " + " & ".join(sids) + r" & Mean & $\Delta$ \\")
    print(r"\midrule")
    for title, d, only in cols:
        cells = []
        for sid in sids:
            score, haz, same = table[(sid, title)]
            if same:
                cells.append("$=$")
            else:                                     # math mode: a true minus sign for negative scores
                cells.append(f"${score:.1f}" + (f"^{{{haz:.1f}}}$" if haz > 0 else "$"))
        keys = [k for k in base if k in d]
        mean = np.mean([d[k]["score"] for k in keys])
        hz = np.mean([d[k]["outcome"] == "hazard" for k in keys]) * 100
        if d is base:
            delta = "--"
        else:
            diff = np.array([d[k]["score"] - base[k]["score"] for k in keys])
            delta = f"${diff.mean():+.1f}\\pm{diff.std(ddof=1) / np.sqrt(len(diff)):.1f}$"
        mcell = f"${mean:.1f}" + (f"^{{{hz:.2f}}}$" if hz > 0 else "$")
        print(f"{names.get(title, title)} & " + " & ".join(cells) + f" & {mcell} & {delta} \\\\")


if __name__ == "__main__":
    main()
