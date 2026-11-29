"""Question 5: measurement noise of the gust residual, for the Kalman gust estimator (submissions/gust_kf.py).

Run from the starter_kit folder, inside the conda env:
    python scripts/q5_gust_noise.py [first_seed:last_seed]          (default 300:312, disjoint from tuning/validation)
The gust estimators measure the lateral acceleration residual r_k = (v_x,k+1 - v_x,k)/DT - (engine + known wind) of the
step just flown. In the simulator that residual equals the OU gust g_k applied during the step plus noise (Gymnasium's
random engine dispersion, contact-free model errors). Here the true g_k is read from the simulator (analysis only) and
the noise r_k - g_k is collected on airborne steps of the submitted controller, split by main engine on/off.
Prints its variance (R) per scenario and overall.
"""
import os
import sys
from multiprocessing import Pool

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "submissions"))


def collect(args):
    sid, seeds = args
    import warnings
    warnings.filterwarnings("ignore")
    os.environ["HAZARD_CFG"] = "{}"
    from lander.env import FuelLander
    from lander.scenarios import SCENARIOS
    from lander.params import P
    from lander.model import DT
    from lander.wind import known_wind, engine_powers
    from hazard_cascade import make_policy
    sc = SCENARIOS[sid]
    env = FuelLander(sc)
    pol = make_policy(sc.public_dict())
    on, off = [], []
    for seed in seeds:
        obs, info = env.reset(seed=seed)
        pol.reset()
        for k in range(sc.max_steps + 5):
            a = np.asarray(pol.act(obs, info), float)
            s = np.asarray(info["state"], float)
            g = env.gust
            airborne = not (env.legs[0].ground_contact or env.legs[1].ground_contact)
            obs, r, term, trunc, info = env.step(a)
            s2 = np.asarray(info["state"], float)
            if airborne and not (env.legs[0].ground_contact or env.legs[1].ground_contact):
                pm, c = engine_powers(a)
                a_model = (P.F * pm * -np.sin(s[4]) + P.F_side * c * np.cos(s[4])) / s[6] + known_wind(sc.wind.__dict__, s[1])
                res = (s2[2] - s[2]) / DT - a_model
                (on if pm > 0 else off).append(res - g)
            if term or trunc:
                break
    env.close()
    return sid, np.array(on), np.array(off)


def main():
    a, b = map(int, (sys.argv[1] if len(sys.argv) > 1 else "300:312").split(":"))
    from lander.scenarios import SCENARIOS
    with Pool(8) as pool:
        res = pool.map(collect, [(sid, list(range(a, b))) for sid in SCENARIOS])
    print(f"seeds {a}-{b - 1}: residual noise r - g on airborne steps (m/s^2)")
    print("scenario | engine on: steps, mean, std | engine off: steps, mean, std")
    allon, alloff = [], []
    for sid, on, off in res:
        allon.append(on)
        alloff.append(off)
        so = f"{len(off):5d}  {off.mean():+.3f}  {off.std():.3f}" if len(off) else "    0      -       -"
        print(f"{sid}      | {len(on):5d}  {on.mean():+.3f}  {on.std():.3f} | {so}")
    on, off = np.concatenate(allon), np.concatenate(alloff)
    print(f"all      | {len(on):5d}  {on.mean():+.3f}  {on.std():.3f} | {len(off):5d}  {off.mean():+.3f}  {off.std():.3f}")
    print(f"R_on = {on.var():.3f}, R_off = {off.var():.3f} (m/s^2)^2; lag-1 autocorrelation (engine on) "
          f"{np.corrcoef(on[:-1], on[1:])[0, 1]:+.3f}")


if __name__ == "__main__":
    main()
