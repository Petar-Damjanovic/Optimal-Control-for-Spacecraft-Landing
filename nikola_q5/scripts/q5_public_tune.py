"""Question 5, public leaderboard only: choose per-scenario settings ON THE PUBLIC SEEDS 1000-1009 (user's request).

This deliberately overfits the 10 public seeds per scenario: every variant below is flown on them, and each
scenario then takes the setting that scored best there (scripts/q5_public_select.py). The choice depends only on
the scenario (spec["sid"]), never on the seed, so the policy still uses nothing but obs, info and spec.

    python scripts/q5_public_tune.py [--scenarios S01,S02] [variant ...]      (default: every variant)
Rows: results/tune_q5_rows/pub-<variant>_1000-1009.json (lines appended to results/tune_q5.md, as tune_q5.py).
"""
import json
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
from tune_q5 import run          # noqa: E402

SEEDS = list(range(1000, 1010))
OURS = {"switch": None}            # hazard_cascade's own controller in every scenario
GOOD = {"switch": "always"}        # the good-format controller in every scenario


def ours(**kw):
    return dict(OURS, **kw)


def good(**kw):
    return dict(GOOD, good_cfg=kw) if kw else dict(GOOD)


VARIANTS = {
    "ours": ours(),
    "ours-tgo1.0": ours(tgo_margin=1.0), "ours-tgo1.05": ours(tgo_margin=1.05), "ours-tgo1.2": ours(tgo_margin=1.2),
    "ours-vg0.9": ours(v_gate=0.9), "ours-vg1.6": ours(v_gate=1.6), "ours-vg2.0": ours(v_gate=2.0),
    "ours-yg0.7": ours(y_gate=0.7), "ours-yg1.5": ours(y_gate=1.5),
    "ours-vtd0.7": ours(v_td=0.7), "ours-vtd1.3": ours(v_td=1.3), "ours-vtd1.6": ours(v_td=1.6),
    "ours-tb1.5": ours(term_brake=1.5), "ours-tb3": ours(term_brake=3.0),
    "ours-bm1.5": ours(brake_margin=1.5), "ours-bm2.5": ours(brake_margin=2.5),
    "ours-der.85": ours(derate=0.85), "ours-der.95": ours(derate=0.95),
    "ours-re15": ours(replan_every=15), "ours-re40": ours(replan_every=40),
    "ours-cvx.3": ours(cone_vx=0.3), "ours-cvx.8": ours(cone_vx=0.8),
    "ours-cvxt1": ours(cone_vx_t=1.0), "ours-cvxt2": ours(cone_vx_t=2.0),
    "ours-eps0": ours(dr_eps=0.0), "ours-eps.005": ours(dr_eps=0.005), "ours-norobust": ours(robust=None),
    "ours-scp": ours(guidance="scp"),
    "ours-th20": ours(theta_plan=20.0), "ours-th30": ours(theta_plan=30.0),
    "ours-txm.7": ours(term_xmax=0.7), "ours-txm1.5": ours(term_xmax=1.5),
    "ours-coast": ours(coast=True),
    "ours-coasthi": ours(coast_hi=True, coast_clear=1.5, coast_room=1.5),
    "ours-coastfree": ours(coast_hi=True, coast_clear=-100.0),
    "ours-coastfree3": ours(coast_hi=True, coast_clear=-100.0, coast_final=3.0),
    "ours-kf": ours(gust_kf=True),
    "ours-tk.6": ours(term_kx=0.6, term_vxr=0.5),
    "ours-ft.2": ours(free_t=0.2), "ours-ft.5": ours(free_t=0.5),
    "ours-xt.3": ours(x_tol_haz=0.3), "ours-xt.7": ours(x_tol_haz=0.7),
    "ours-gm.1": ours(gate_margin=0.1), "ours-gm.4": ours(gate_margin=0.4),
    "ours-gp.1": ours(gate_pad=0.1), "ours-gp.5": ours(gate_pad=0.5),
    "ours-cone60": ours(cone_deg=60.0), "ours-cone85": ours(cone_deg=85.0),
    "good": good(),
    "good-clr.05": good(clearance=0.05), "good-clr.15": good(clearance=0.15),
    "good-gm1.3": good(gust_multiplier=1.3), "good-gm2": good(gust_multiplier=2.0),
    "good-rs5": good(replan_steps=5), "good-rs15": good(replan_steps=15),
    "good-ad.1": good(attitude_delay=0.1), "good-ad.2": good(attitude_delay=0.2),
    "good-N20": good(N=20), "good-N40": good(N=40),
    "good-scp2": good(scp_iterations=2),
}


def main():
    args, sids = sys.argv[1:], None
    if args[:1] == ["--scenarios"]:
        sids, args = args[1].split(","), args[2:]
    names = args or list(VARIANTS)
    print(f"public seeds 1000-1009, scenarios {','.join(sids) if sids else 'all'}", flush=True)
    for n in names:
        over = json.loads(n) if n.startswith("{") else VARIANTS[n]
        run(f"pub-{n}", over, SEEDS, sids)


if __name__ == "__main__":
    main()
