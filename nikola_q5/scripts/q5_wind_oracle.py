"""Question 5: how much would a better wind estimate be worth? Upper bound with a perfect gust estimate.

Both controllers (hazard_cascade.py and good_controller.py, combined by switch="good") know the mean wind and the
shear from the scenario and estimate only the Ornstein-Uhlenbeck gust, with lander.wind.GustEstimator (exponential
filter of the lateral acceleration residual). This analysis replaces that estimate by the simulator's true gust (the
value that acts during the next step) -- information no policy has, so it bounds what ANY better estimator could give.

    mode "log":    the submission unchanged; records the estimation error xi_hat - xi while airborne
    mode "oracle": xi_hat := true gust at every step (the controllers' gust prediction xi_hat exp(-t/tau) then is the
                   exact conditional expectation of the future gust)

    python scripts/q5_wind_oracle.py [first_seed last_seed+1]     (default seeds 200-279: held-out tuning seeds)
Writes results/q5_wind_oracle.md and results/q5_wind_oracle_rows.json.
"""
import json
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)


def fly(args):
    mode, sid, seeds = args
    import warnings
    warnings.filterwarnings("ignore")
    import lander.wind as W
    from lander.env import FuelLander, score_episode
    from lander.evaluate import get_factory
    from lander.scenarios import SCENARIOS
    state = dict(true=0.0, airborne=True, err=[])
    orig = W.GustEstimator.update

    def update(self, s, a_prev):
        xi = orig(self, s, a_prev)
        if mode == "oracle":
            self.xi_hat = state["true"]
            return self.xi_hat
        if state["airborne"] and self.prev_s is not None:
            state["err"].append(xi - state["true"])
        return xi

    W.GustEstimator.update = update
    make_policy = get_factory(os.path.join(ROOT, "submissions", "submission.py"))
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    policy = make_policy(sc.public_dict())                  # as lander.evaluate: one policy per scenario
    rows = []
    for seed in seeds:
        obs, info = env.reset(seed=seed)
        policy.reset()
        for k in range(sc.max_steps + 5):
            state["true"] = float(env.gust)                 # the gust that acts during this step
            state["airborne"] = not (obs[6] > 0.5 or obs[7] > 0.5)
            a = np.asarray(policy.act(obs, info), float).reshape(2)
            obs, r, term, trunc, info = env.step(a)
            if term or trunc:
                break
        out = info["outcome"] or "timeout"
        rows.append(dict(mode=mode, scenario=sid, seed=int(seed), outcome=out, score=score_episode(out, env.fuel),
                         fuel=float(env.fuel)))
    env.close()
    e = np.array(state["err"])
    return rows, (mode, sid, float(np.sqrt(np.mean(e ** 2))) if len(e) else np.nan)


def main():
    from lander.scenarios import SCENARIOS
    a, b = (int(sys.argv[1]), int(sys.argv[2])) if len(sys.argv) > 2 else (200, 280)
    seeds = list(range(a, b))
    sids = list(SCENARIOS)
    jobs = [(m, sid, seeds) for m in ("log", "oracle") for sid in sids]
    with Pool(10) as pool:
        out = pool.map(fly, jobs)
    rows = [r for rs, _ in out for r in rs]
    rms = {(m, sid): v for _, (m, sid, v) in out}
    A = {(r["scenario"], r["seed"]): r for r in rows if r["mode"] == "log"}
    B = {(r["scenario"], r["seed"]): r for r in rows if r["mode"] == "oracle"}
    keys = sorted(A)
    d = np.array([B[k]["score"] - A[k]["score"] for k in keys])
    fails = lambda E, ks: sum(E[k]["outcome"] != "success" for k in ks)
    lines = [f"Perfect gust estimate (oracle) vs the submission, seeds {a}-{b - 1} ({len(seeds)} per scenario), paired.",
             "", f"Overall: {np.mean([A[k]['score'] for k in keys]):.2f} -> {np.mean([B[k]['score'] for k in keys]):.2f}, "
             f"difference {d.mean():+.2f} +- {d.std(ddof=1) / np.sqrt(len(d)):.2f}, failures {fails(A, keys)} -> {fails(B, keys)}",
             "", "| scenario | gust std (m/s^2) | gust tau (s) | estimate RMS error (m/s^2) | submission | oracle | "
             "difference | failures | fuel per landing |", "|---|---|---|---|---|---|---|---|---|"]
    for sid in sids:
        ks = [k for k in keys if k[0] == sid]
        dd = np.array([B[k]["score"] - A[k]["score"] for k in ks])
        w = SCENARIOS[sid].wind
        fa = np.mean([A[k]["fuel"] for k in ks if A[k]["outcome"] == "success"])
        fb = np.mean([B[k]["fuel"] for k in ks if B[k]["outcome"] == "success"])
        lines.append(f"| {sid} | {w.gust_std:.2f} | {w.gust_tau:.2f} | {rms[('log', sid)]:.2f} | "
                     f"{np.mean([A[k]['score'] for k in ks]):.1f} | {np.mean([B[k]['score'] for k in ks]):.1f} | "
                     f"{dd.mean():+.2f} +- {dd.std(ddof=1) / np.sqrt(len(dd)):.2f} | {fails(A, ks)} -> {fails(B, ks)} | "
                     f"{fa:.3f} -> {fb:.3f} |")
    text = "\n".join(lines)
    print(text)
    with open(os.path.join(ROOT, "results", "q5_wind_oracle.md"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    with open(os.path.join(ROOT, "results", "q5_wind_oracle_rows.json"), "w") as f:
        json.dump(rows, f)


if __name__ == "__main__":
    main()
