"""Question 5.3: the ablation runs of the submitted controller (v8) on training seeds 0-199, one core component
disabled at a time, through scripts/q5_validate.py (8 processes; about 45 minutes in all).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_ablation_runs.py
Writes results/q5_abl8_<name>_train.json (runs whose file exists are skipped); the scenarios a variant does not
change are copied from the submitted controller's run results/q5_v8s06_train.json (--fill). Then
    python scripts/q5_ablation_table.py
prints the table of the report.
"""
import json
import os
import sys
import time

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
OURS = "S01,S02,S03,S04,S06,S09,S10"                   # the scenarios flown by controller A
VARIANTS = [                                           # (name, HAZARD_CFG overrides, scenarios it changes)
    ("abl8_nohaz", {"hazards": False}, None),
    ("abl8_norobust", {"robust": None, "term_mpc": {"kappa": 0.0}, "good_extra": {"robust": False}}, None),
    ("abl8_nompc", {"term_mpc": None}, OURS),
    ("abl8_nobarrier", {"ceil_guard": None}, OURS),
    ("abl8_scp", {"guidance": "scp"}, OURS),
    ("abl8_nocap", {"cone_vx": None}, OURS),
    ("abl8_noswitch", {"switch": None, "scenario_tuned": False}, "S05,S07,S08"),
    ("abl8_nowind", {"plan_wind": False}, OURS),
]

if __name__ == "__main__":
    os.chdir(ROOT)
    sys.path.insert(0, os.path.join(ROOT, "scripts"))
    import q5_validate
    for name, over, only in VARIANTS:
        if os.path.exists(os.path.join(ROOT, "results", f"q5_{name}_train.json")):
            print("skip", name, flush=True)
            continue
        argv = [name, json.dumps(over), "--splits", "train", "--n", "200"]
        if only:
            argv += ["--scenarios", only, "--fill", "v8s06"]
        sys.argv = ["q5_validate.py"] + argv
        t0 = time.time()
        q5_validate.main()
        print(f"=== {name} done in {time.time() - t0:.0f} s", flush=True)
