"""Question 3.1, last bullet: the SOCP versus the nonconvex SLSQP baseline on Case A (N = 20, t_f fixed).

Run from the starter_kit folder, inside the conda env (SLSQP needs scipy):
    conda run --no-capture-output -n env python scripts/q31_compare.py
SLSQP takes several minutes for its 12 random initial guesses. The tables are printed and saved to
figures/q31_comparison.md.
"""
import os
import sys
import time

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.params import P                                        # noqa: E402
from lander.lcvx import LanderSOCP, solve_min_fuel, is_lossless   # noqa: E402
from lander.nonconvex import nonconvex_baseline                    # noqa: E402

CASE_A = np.array([-6.0, 10.0, -2.0, -1.0])
N_CMP, N_STARTS, SEED, N_REPEAT = 20, 12, 0, 20
LINES = []


def out(text=""):
    print(text, flush=True)
    LINES.append(text)


def main():
    sol40, _ = solve_min_fuel(LanderSOCP(P), CASE_A)             # the SOCP optimum of Question 3.1 (N = 40)
    tf = sol40.tgo
    if LanderSOCP(P, N=N_CMP).solve(CASE_A, tf) is None:         # same t_f must be feasible with N = 20
        tf = solve_min_fuel(LanderSOCP(P, N=N_CMP), CASE_A)[0].tgo
        out(f"(the N = {N_CMP} SOCP is infeasible at the N = 40 optimum; using its own optimum instead)")
    out(f"Case A, N = {N_CMP}, t_f fixed at {tf:.4f} s (SOCP optimum of Question 3.1)")

    # SOCP: a fresh problem, so that the first solve includes the one-time DPP compilation
    t0 = time.perf_counter()
    prob = LanderSOCP(P, N=N_CMP)
    t_build = time.perf_counter() - t0
    t0 = time.perf_counter()
    sol = prob.solve(CASE_A, tf)
    t_first = time.perf_counter() - t0
    reps = []
    for _ in range(N_REPEAT):
        t0 = time.perf_counter()
        prob.solve(CASE_A, tf)
        reps.append(time.perf_counter() - t0)
    gap = float(np.max(sol.relaxation_gap / sol.sigma))
    out(f"SOCP: fuel {1e3 * sol.fuel:.3f} g, status {sol.status}, certified {is_lossless(sol)} (max relative gap "
        f"{gap:.1e}); build {1e3 * t_build:.1f} ms, first solve {1e3 * t_first:.1f} ms, later solves median "
        f"{1e3 * np.median(reps):.1f} ms")

    # SLSQP on the original nonconvex problem (P), 12 random initial guesses
    out(f"SLSQP: {N_STARTS} random initial guesses (seed {SEED}), this takes several minutes ...")
    t0 = time.perf_counter()
    runs = nonconvex_baseline(CASE_A, tf, N=N_CMP, n_starts=N_STARTS, seed=SEED)
    t_total = time.perf_counter() - t0
    conv = sum(r["converged"] for r in runs)
    feas = sum(r["feasible"] for r in runs)
    fuel_f = np.array([1e3 * r["fuel"] for r in runs if r["feasible"]])
    times = np.array([r["time"] for r in runs])

    out()
    out("| Method | Fuel (g) | Converged | Feasible | Time per solve |")
    out("|---|---|---|---|---|")
    out(f"| SOCP (Clarabel), first solve | {1e3 * sol.fuel:.2f} | 1/1 | 1/1 | {1e3 * t_first:.1f} ms (incl. compilation) |")
    out(f"| SOCP (Clarabel), later solves | {1e3 * sol.fuel:.2f} | {N_REPEAT}/{N_REPEAT} | {N_REPEAT}/{N_REPEAT} | "
        f"{1e3 * np.median(reps):.1f} ms (median of {N_REPEAT}) |")
    if len(fuel_f):
        fuel_txt = f"{fuel_f.min():.2f} / {np.median(fuel_f):.2f} / {fuel_f.max():.2f}"
    else:
        fuel_txt = "none feasible"
    out(f"| SLSQP, {N_STARTS} random starts (min / median / max) | {fuel_txt} | {conv}/{N_STARTS} | {feas}/{N_STARTS} | "
        f"{times.min():.1f} / {np.median(times):.1f} / {times.max():.1f} s |")
    out()
    out(f"SLSQP total wall-clock time {t_total:.0f} s; median SLSQP / median later SOCP solve = "
        f"{np.median(times) / np.median(reps):.0f}x")
    if len(fuel_f):
        out(f"best feasible SLSQP fuel minus SOCP fuel: {fuel_f.min() - 1e3 * sol.fuel:+.3f} g")
    out()
    out("| Start | Converged | Feasible | Fuel (g) | Time (s) |")
    out("|---|---|---|---|---|")
    for j, r in enumerate(runs):
        out(f"| {j} | {'yes' if r['converged'] else 'no'} | {'yes' if r['feasible'] else 'no'} | "
            f"{1e3 * r['fuel']:.2f} | {r['time']:.1f} |")

    os.makedirs(os.path.join(ROOT, "figures"), exist_ok=True)
    with open(os.path.join(ROOT, "figures", "q31_comparison.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")
    print("  -> figures/q31_comparison.md")


if __name__ == "__main__":
    main()
