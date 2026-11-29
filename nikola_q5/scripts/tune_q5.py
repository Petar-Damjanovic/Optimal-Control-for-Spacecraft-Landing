"""Screen variants of the hazard-aware cascade (submissions/hazard_cascade.py) on held-out training seeds.

Run from the starter_kit folder, inside the conda env:
    conda run --no-capture-output -n env python scripts/tune_q5.py [--seeds 200:220] variant [variant ...]
A variant is a name from VARIANTS, or a JSON dict of CONFIG overrides. Tuning uses seeds 200+ so that the
validation seeds 0-199 and the public seeds stay untouched. Rows are appended to results/tune_q5.md.
"""
import json
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.evaluate import evaluate            # noqa: E402
from lander.scenarios import SCENARIOS          # noqa: E402

SOURCE = os.path.join(ROOT, "submissions", "hazard_cascade.py")
VARIANTS = {
    "default":      {},
    "gate1":        dict(gate_clear=False),
    "zone1.8":      dict(gate_zone=1.8),
    "xtol0.5":      dict(x_tol_haz=0.5),
    "gate1+xtol0.5": dict(gate_clear=False, x_tol_haz=0.5),
    "margin0.1":    dict(margin=0.1),
    "margin0.3":    dict(margin=0.3),
    "term3":        dict(term_zone=3.0),
    # round 2 (base: x_tol 0.5, now the default)
    "base":         {},
    "wind":         dict(plan_wind=True),
    "cone75":       dict(cone_deg=75.0),
    "wind+cone75":  dict(plan_wind=True, cone_deg=75.0),
    "theta18":      dict(theta_plan=18.0),
    "wind+theta20": dict(plan_wind=True, theta_plan=20.0),
    # round 3 (base: wind + cone75, now the default): the S05 canyon fixes
    "lat":          dict(lat_priority=True),
    "xmax1":        dict(term_xmax=1.0),
    "lat+xmax1":    dict(lat_priority=True, term_xmax=1.0),
    # round 4: the two papers -- GCS corridors (Marcucci et al.) and Wasserstein-DRO margins (Kuhn et al.)
    "gcs":                  dict(guidance="gcs"),
    "gcs+dr.05":            dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0),
    "gcs+dr.05e":           dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.005),
    "gcs+dr.1e":            dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.1, dr_eps=0.005),
    "gcs+m.2+dr.05":        dict(guidance="gcs", robust="wdro", margin=0.2, dr_eta=0.05, dr_eps=0.0),
    "scp+dr.05e":           dict(robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.005),
    # round 5: the terminal-drift failures (lateral speed at the terminal switch); term_center (descend at the gate
    # speed while |v_x| > 0.5) had no effect and was removed from the controller afterwards
    "gcs+dr.05+cvx.5":      dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0, cone_vx=0.5),
    "gcs+dr.05+tc.5":       dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0, term_center=0.5),
    "gcs+dr.05+cvx.5+tc.5": dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0, cone_vx=0.5,
                                 term_center=0.5),
    # round 6 (base: cone_vx 0.5): guidance x robustness, all scenarios
    "scp+cvx.5":            dict(cone_vx=0.5),
    "gcs+cvx.5":            dict(guidance="gcs", cone_vx=0.5),
    "scp+dr.05+cvx.5":      dict(robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0, cone_vx=0.5),
    "gcs+dr.05+cvx.3":      dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0, cone_vx=0.3),
    "gcs+m0+cvx.5":         dict(guidance="gcs", margin=0.0, cone_vx=0.5),          # no tightening at all
    "gcs+dr.05e.0025+cvx.5": dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0025, cone_vx=0.5),
    # round 7 (base: GCS + WDRO eta 0.05, eps 0.0025): length of the lateral-speed cap window (2 s so far)
    "F+cvx.5t1":            dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0025, cone_vx=0.5,
                                 cone_vx_t=1.0),
    "F+cvx.5t1.5":          dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0025, cone_vx=0.5,
                                 cone_vx_t=1.5),
    "F+cvx.4t1":            dict(guidance="gcs", robust="wdro", margin=0.0, dr_eta=0.05, dr_eps=0.0025, cone_vx=0.4,
                                 cone_vx_t=1.0),
    # F+cvx.5t1.5 (75.1 on seeds 200-279, +2.8 +- 0.9 over the 2 s window) became the submitted CONFIG
    # round 8 (base: that CONFIG; validation failures: S05 descents started at the gate height while crossing the
    # canyon, or 0.4-0.5 m off-centre in a canyon with +-0.7 m of room)
    "F+tvx.5":              dict(term_vx=0.5),
    "F+xa.4":               dict(xtol_allow=0.4),
    "F+xa.6":               dict(xtol_allow=0.6),
    "F+tvx.5+xa.4":         dict(term_vx=0.5, xtol_allow=0.4),
    # round 9: the failure analysis of the validation run -- (a) the cap and the approach cone constrained the current
    # state, so replans became infeasible and the lander looped until the tank was empty (free_t: leave the first
    # 0.3 s free); (b) thrust from |a_cmd| before the attitude is reached climbed off the map (thrust_proj)
    "G":                    dict(free_t=0.3, thrust_proj=True),
    "G-proj":               dict(free_t=0.3),
    "G+xa.4":               dict(free_t=0.3, thrust_proj=True, xtol_allow=0.4),
    "G+tvx.5":              dict(free_t=0.3, thrust_proj=True, term_vx=0.5),
    # round 10 (base H = free_t 0.3 alone, 78.1, +3.0 +- 0.8; thrust_proj added hazards, S02 sank onto its rock)
    "H+tvx.5":              dict(free_t=0.3, term_vx=0.5),
    "H+vlim1":              dict(free_t=0.3, thrust_vlim=1.0),
    "H+vlim1+tvx.5":        dict(free_t=0.3, thrust_vlim=1.0, term_vx=0.5),
    # thrust = projection of a_cmd on the achievable (clipped) thrust direction: S09 seed 18 climbed out because the
    # tracker asked to accelerate downwards and |a_cmd| gave full thrust at the -35 deg tilt limit
    "H+tgt":                dict(free_t=0.3, thrust_proj="target"),
    "H+tgt+tvx.5":          dict(free_t=0.3, thrust_proj="target", term_vx=0.5),
    # round 11 (H+tgt -0.9 +- 0.5, H+tvx.5 -3.1 +- 0.7: not adopted): planned lateral speed bound against the
    # overshoots past map edges close to the pad (S04, S09, S10) and the climbs that followed them
    "H+vx3":                dict(free_t=0.3, vx_max=3.0),
    "H+vx4":                dict(free_t=0.3, vx_max=4.0),
    # round 12 (base: the validated CONFIG = H, with the WDRO samples re-collected on it): carry the guidance through
    # the descent -- no raised gate, so the GCS corridor (the canyon strip in S05) brings the lander down to 1 m
    "final":                {},
    "LG":                   dict(gate_clear=False),
    "LG+tz1":               dict(gate_clear=False, term_zone=1.0),
    # LG -1.8 +- 0.9 (S05 hazards 8 -> 21: the guided dive into the 1.4 m slot turns too sharply at the canyon
    # mouth for the tracking margin): not adopted. Round 13: stronger lateral loop in the terminal descent
    "TK1":                  dict(term_kx=1.0, term_vxr=0.6),
    "TK.6":                 dict(term_kx=0.6, term_vxr=0.5),
    # round 14: fuel (the leader uses 3.37 s per landing, we 3.75; fuel = 0.5 x flight time at the 50 % floor):
    # coast arcs in the guidance (thrust set ||T|| <= rho2 where the engine can hover), free fall then harder
    # braking in the terminal descent, no 10 % time margin
    "C":                    dict(coast=True),
    "C+T3":                 dict(coast=True, term_off=True, term_brake=3.0, brake_margin=1.25),
    "C+T3+tm1":             dict(coast=True, term_off=True, term_brake=3.0, brake_margin=1.25, tgo_margin=1.0),
    "T3":                   dict(term_off=True, term_brake=3.0, brake_margin=1.25),
    # round 15 (C -2.0 +- 1.1, C+T3 -5.6, T3 -4.9: engine-off arcs lose the lateral authority near hazards, the
    # hard brake crashes on the S08 ledge; not adopted): flight-time levers that keep the engine on
    "tm1":                  dict(tgo_margin=1.0),
    "tm1.05":               dict(tgo_margin=1.05),
    "vg1.6":                dict(v_gate=1.6),
    # round 16 (none of round 15 adopted): coasting only where it cannot hurt -- engine-off arcs high above every
    # hazard (altitude floor) and never in the plan's last 2-3 s (powered final approach)
    "CH-room1.5":           dict(coast_hi=True, coast_clear=1.5, coast_room=1.5),
    "CF":                   dict(coast_hi=True, coast_clear=-100.0),
    "CF-3s":                dict(coast_hi=True, coast_clear=-100.0, coast_final=3.0),
    # round 17 (no coasting variant adopted): Kalman filter of the OU gust (submissions/gust_kf.py) -- the tube
    # analysis of the terminal descent showed the wind-estimate error drives the lateral drift where it fails
    "KF":                   dict(gust_kf=True),
    "KF-hover":             dict(gust_kf="hover"),
    # round 18 (KF -0.1 +- 0.9, not adopted): the good-format controller's barrier safety filter (safety_filter.py)
    # on our thrust commands -- its controller lands 799/800 of these episodes with the filter on every command
    "SF-term":              dict(safety="terminal"),
    "SF-all":               dict(safety="all"),
    # round 19 (base: CONFIG with switch="good", validated +2.79 +- 0.40 on seeds 0-199): engine cut-off at
    # touchdown -- both controllers burned >= 50 % on one leg and relit when the lander rocked (0.11 s of fuel per
    # public landing after the first contact, up to 0.68 s)
    "switch":               {},
    "TD-first":             dict(td_cut="first"),
    "TD-both":              dict(td_cut="both"),
    # round 19 result (not adopted): TD-first -19.09 +- 1.39 (143 crashes: the burn on one leg is the shock
    # absorber), TD-both -1.64 +- 0.40 (17 off_pad: the relight restores a dropped leg-contact flag)
    # ===== BEGIN ADDED (v6) =====
    # round 20 (2026-11-25, after v5): the S10 climbs out of the map top. With the engine able to hover, its 50 %
    # minimum nearly cancels gravity (vertical braking 0.3-1.8 m/s^2), so a climb started 2 m below the top cannot be
    # stopped; the climbs start when a lateral demand beyond the tilt limit is flown with thrust |a_cmd|
    "v5":                   {},
    "ceil3":                dict(ceil_plan=3.0),
    "ceil4":                dict(ceil_plan=4.0),
    "ceil5":                dict(ceil_plan=5.0),
    "vprio":                dict(alloc="vprio"),
    "ceil4-vprio":          dict(ceil_plan=4.0, alloc="vprio"),
    "guard1":               dict(ceil_guard=1.0),
    "ceil4-guard1":         dict(ceil_plan=4.0, ceil_guard=1.0),
    "guard2":               dict(ceil_guard=2.0),
    "guard2.5":             dict(ceil_guard=2.5),
    "guard3":               dict(ceil_guard=3.0),
    "guard4":               dict(ceil_guard=4.0),
    # results (seeds 200-279, the 7 scenarios this controller flies; v5 81.2, failures S02 1, S10 3 out): ceil3 80.8
    # (S10 outs 3 -> 1 but more fuel, S01 -2: a lower ceiling also reshapes the GCS regions), ceil4 71.9 and ceil5
    # 52.8 (27 / 92 crashes in S02, S04, S06: their starts are 0.8-1.3 m below that ceiling), vprio 80.8 (S10
    # failures 3 -> 4, on other seeds). Barrier on the map top (engine off while the climb could not be stopped
    # with the 50 % minimum ceil_guard metres below the top), paired against v5: guard1 +0.14 +- 0.15, guard2
    # +0.42 +- 0.23, guard2.5 +0.35 +- 0.30, guard3 +0.66 +- 0.27 (S10 +4.18 +- 1.82, failures 3 -> 0, 0.22 s less
    # fuel per S10 landing: the cut arcs are flown engine-off), guard4 +0.57 +- 0.29 -> ceil_guard=3.0 adopted
    # round 21 (2026-11-26): fuel in S05, S09, S10 (fuel ~ 0.5 x flight time: the engine sits at its 50 % floor)
    # S05: our controller (v6, with the descent MPC) instead of the good-format one, or lighter good-format settings
    "S05-ours":             dict(switch=None),
    "S05-ours-gp":          dict(switch=None, gate_pad=0.1),
    "S05-good-ad":          dict(good_cfg=dict(attitude_delay=0.1)),
    "S05-good-rs":          dict(good_cfg=dict(replan_steps=15, attitude_delay=0.1)),
    # S09 / S10: coasting arcs, shorter time margins, faster gate / touchdown
    "F-coast":              dict(coast=True),
    "F-coast-t12":          dict(coast=True, tgo_margin=1.2),
    "F-coasthi":            dict(coast_hi=True),
    "F-vtd16":              dict(v_td=1.6),
    "F-tgo10":              dict(tgo_margin=1.0),
    "F-vg16":               dict(v_gate=1.6),
    # results (seeds 200-279, paired against guard3 = v6): S05 (80 eps vs the good-format controller) ours +0.88 +-
    # 1.81 (0.52 s less fuel per landing, 1 hazard: it starts the final descent 1 m off-centre at 2.3 m/s), ours-gp
    # +0.90 +- 1.87 (1 hazard), good-ad +0.63 +- 0.13, good-rs -0.3. S09 / S10: coast +3.29 +- 0.31 / -5.99 (5
    # failures), coasthi +2.22 +- 0.33 / -0.89 +- 0.49, tgo10 +1.80 +- 0.30 / +1.00 +- 0.40, vtd16 hard landings,
    # vg16 -0.51 / -1.83
    # round 22: combinations; S05 on 200 fresh seeds 400-599 (one failure in 80 is too little to choose on)
    "F-coast-t10":          dict(coast=True, tgo_margin=1.0),
    "F-coasthi-t10":        dict(coast_hi=True, tgo_margin=1.0),
    "F-t10-tb3":            dict(tgo_margin=1.0, term_brake=3.0),
    "F-t10-d95":            dict(tgo_margin=1.0, derate=0.95),
    "S05-base":             {},
    "S05-good-ad05":        dict(good_cfg=dict(attitude_delay=0.05)),
    "S05-ours-xm05":        dict(switch=None, term_xmax=0.5),
    "S05-ours-tvx":         dict(switch=None, term_vx=0.8),
    # results: S09 / S10 (200-279 vs guard3) coast-t10 83 / 69 (7 failures), coasthi-t10 +2.52 / -1.36 (1 hazard),
    # t10-tb3 +1.08 / +0.28, t10-d95 +1.60 / -0.04 (1 hard). S05 on seeds 400-599 (200 eps, vs S05-base 73.55):
    # good-ad +0.64 +- 0.09, good-ad05 +1.18 +- 0.09 (no failures), ours 68.4 (11 failures: the 1 in 80 on 200-279
    # was luck), ours-gp 69.5 (10), ours-xm05 70.0 (8), ours-tvx 74.5 (1 crash: no final descent while |v_x| > 0.8)
    # round 23: confirmations on the other seed sets
    "S05-good-ad0":         dict(good_cfg=dict(attitude_delay=0.0)),
    "S05-ours-tvx05":       dict(switch=None, term_vx=0.5),
    "v6-base":              {},
    # results: S05 good-ad0 +1.52 +- 0.21 (200-279) / +1.45 +- 0.13 (400-599), no failures -> adopted; ours-tvx
    # +2.16 +- 0.54 / +0.98 +- 0.72 (1 crash), ours-tvx05 worse; S09 (400-599 vs v6-base) coast +5.21 +- 0.64 ->
    # adopted, coasthi +4.43, tgo10 +3.40; S10 tgo10 +0.03 +- 0.69 on 400-599 (2 outs): did not hold
    # round 24: S10 only (these are HAZARD_CFG overrides; SCENARIO_TUNED has no S10 entry)
    "S10-re40":             dict(replan_every=40),
    "S10-re15":             dict(replan_every=15),
    "S10-t105":             dict(tgo_margin=1.05),
    "S10-capt1":            dict(cone_vx_t=1.0),
    "S10-cap08":            dict(cone_vx=0.8),
    # results (S10, 200-279 / 400-599 vs guard3 / v6-base): re40 +0.9 / -0.7 (2 failures), re15 -1.1 / -0.4,
    # t105 -2.0 / 0.0, capt1 -3.0 / -1.4, cap08 -1.4 / -1.2: none holds. v7 (S05 good attitude_delay 0, S09 coast)
    # validated on seeds 0-199: 81.52 -> 82.07 (+0.55 +- 0.04), public 81.84 -> 82.54
    # round 25: plan thrust smoothing (thrust_smooth: first thrust within smooth_cone deg of the body axis)
    "S10-smooth":           dict(thrust_smooth=True),
    "S10-smooth20":         dict(thrust_smooth=True, smooth_cone=20.0),
    # results: smooth -9.80 +- 3.21 / -10.67 +- 2.19 (failures 0 -> 5 / 0 -> 14), smooth20 -10.04 / -11.23: rejected
    # round 26 (v8): replanning rate and replanning on drift, on the never-used seeds 600-799 (confirmation: 800-999);
    # S04 keeps its own replan_every=40 from SCENARIO_TUNED, so re15 / re40 leave it unchanged
    "v7-base":              {},
    "re15":                 dict(replan_every=15),
    "re40":                 dict(replan_every=40),
    "drift03":              dict(replan_drift=0.3),
    "drift05":              dict(replan_drift=0.5),
    "wind10":               dict(replan_wind=1.0),
    # results (600-799, 1400 paired vs v7-base 81.80; v7-base failures 7: 4 of them hard touchdowns): re15 -0.13 +-
    # 0.25, re40 -0.01 +- 0.34 (S10 +2.16, S06 +0.99, S01 -2.94 with 6 crashes), drift03 -0.17 +- 0.24, drift05
    # +0.11 +- 0.11 (S09 +1.05: its 2 hard landings avoided), wind10 -0.06 +- 0.08
    # round 27: slower touchdown target (the failures on the new seeds are mostly hard touchdowns)
    "vtd08":                dict(v_td=0.8),
    "vtd09":                dict(v_td=0.9),
    # ===== END ADDED (v6) =====
}


def run(name, over, seeds, sids=None):
    from multiprocessing import Pool
    from lander.evaluate import _worker
    sids = sids or list(SCENARIOS)
    os.environ["HAZARD_CFG"] = json.dumps(over)
    t0 = time.perf_counter()
    chunks = max(1, 8 // len(sids))                    # few scenarios: split their seeds over the 8 processes
    jobs = [(SOURCE, sid, [int(x) for x in c]) for sid in sids for c in np.array_split(np.array(seeds), chunks) if len(c)]
    with Pool(8) as pool:
        rows = [r for rs in pool.map(_worker, jobs) for r in rs]
    wall = time.perf_counter() - t0
    per = {sid: (np.mean([r["score"] for r in rows if r["scenario"] == sid]) if sid in sids else np.nan)
           for sid in SCENARIOS}
    fails = {}
    for r in rows:
        if r["outcome"] != "success":
            fails[r["outcome"]] = fails.get(r["outcome"], 0) + 1
    line = (f"| {name} | {np.mean([r['score'] for r in rows]):.1f} | "
            f"{100 * np.mean([r['outcome'] == 'success' for r in rows]):.0f}% | "
            + " | ".join(f"{per[s]:.0f}" for s in SCENARIOS)
            + f" | {', '.join(f'{k} {v}' for k, v in sorted(fails.items())) or '-'} | "
              f"{np.mean([r['policy_ms'] for r in rows]):.1f} / {np.max([r['policy_ms'] for r in rows]):.1f} | {wall:.0f} s |")
    print(line, flush=True)
    for sid in sids:                                   # failing seeds, for the diagnosis
        bad = [f"{r['seed']} {r['outcome']}" for r in rows if r["scenario"] == sid and r["outcome"] != "success"]
        if bad:
            print(f"      {sid}: {', '.join(bad)}", flush=True)
    os.makedirs(os.path.join(ROOT, "results", "tune_q5_rows"), exist_ok=True)
    tag = "".join(ch if ch.isalnum() or ch in "-_." else "_" for ch in name)[:80]
    with open(os.path.join(ROOT, "results", "tune_q5_rows", f"{tag}_{seeds[0]}-{seeds[-1]}.json"), "w") as f:
        json.dump(rows, f)
    return line


def main():
    args = sys.argv[1:]
    seeds, sids = range(200, 220), None
    while args and args[0].startswith("--"):
        if args[0] == "--seeds":
            a, b = map(int, args[1].split(":"))
            seeds = range(a, b)
        elif args[0] == "--scenarios":
            sids = args[1].split(",")
        args = args[2:]
    names = args or list(VARIANTS)
    head = "| variant | score | success | " + " | ".join(SCENARIOS) + " | failures | ms/step mean / worst | wall |"
    sep = "|---" * (len(SCENARIOS) + 6) + "|"
    label = f"seeds {seeds.start}-{seeds.stop - 1} ({len(seeds)} per scenario), scenarios {','.join(sids) if sids else 'all'}"
    print(f"{label}\n{head}\n{sep}", flush=True)
    lines = []
    for n in names:
        over = json.loads(n) if n.startswith("{") else VARIANTS[n]
        lines.append(run(n, over, seeds, sids))
    os.makedirs(os.path.join(ROOT, "results"), exist_ok=True)
    with open(os.path.join(ROOT, "results", "tune_q5.md"), "a", encoding="utf-8") as f:
        f.write(label + "\n" + "\n".join([head, sep] + lines) + "\n\n")


if __name__ == "__main__":
    main()
