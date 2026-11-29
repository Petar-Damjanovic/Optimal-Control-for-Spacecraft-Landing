"""Tables for Question 3.2 (Case B, two-stage guidance) and Question 3.3 (Benchmark B1 with certify off and on).

Run from the starter_kit folder, inside the conda env:
    conda run --no-capture-output -n env python scripts/q32_q33_tables.py
Takes about half a minute. The tables are printed and saved to figures/q32_q33_tables.md.
"""
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, ROOT)
sys.path.insert(0, HERE)
from lander.params import P                                                             # noqa: E402
from lander.lcvx import (LanderSOCP, solve_min_fuel, solve_min_landing_error,           # noqa: E402
                         is_lossless, tgo_bounds)
from lander.pointmass import simulate, glide_violation, run_b1, B1_CASES               # noqa: E402
from q3_plots import simulate_clipped, max_rel_gap                                      # noqa: E402

G = -10.0
TAN_GAMMA = np.tan(np.radians(45.0))
CASE_B, FUEL_B = np.array([-6.0, 9.0, -6.0, 0.0]), 0.17
LINES = []


def out(text=""):
    print(text, flush=True)
    LINES.append(text)


def real_engine(sol):
    """Fly the plan with ||T|| clipped to [rho1, rho2]: (final height (m), final speed (m/s), lands?)."""
    x = simulate_clipped(sol)[-1]
    target_x = sol.p[-1, 0]
    lands = abs(x[1]) < 0.05 and np.linalg.norm(x[2:4]) < 0.05 and abs(x[0] - target_x) < 0.05
    return float(x[1]), float(np.linalg.norm(x[2:4])), bool(lands)


# ------------------------------------------------------------------------------------------ Question 3.2
def case_b():
    m0 = P.m_dry + FUEL_B
    t_lo, t_hi = tgo_bounds(P, CASE_B, m0)
    prob = LanderSOCP(P)
    n_feas = {}
    for cert in (True, False):
        best, ev = solve_min_fuel(prob, CASE_B, m0, certify=cert)
        n_feas[cert] = (best is None, sum(np.isfinite(f) for _, f in ev), len(ev))
    dense = sum(prob.solve(CASE_B, t, m0) is not None for t in np.linspace(t_lo, t_hi, 121))
    t0 = time.perf_counter()
    sol, d_star, _ = solve_min_landing_error(P, CASE_B, m0)
    t_guid = time.perf_counter() - t0
    sol_nc, d_nc, _ = solve_min_landing_error(P, CASE_B, m0, certify=False)
    sim = simulate(sol, P, G)
    h, v, lands = real_engine(sol)

    out("## Question 3.2: Case B (r0 = (-6, 9) m, v0 = (-6, 0) m/s, 0.17 kg of fuel)")
    out()
    out("| Quantity | Value |")
    out("|---|---|")
    out(f"| Search interval from `tgo_bounds` | [{t_lo:.2f}, {t_hi:.2f}] s |")
    ok = all(n_feas[c][0] for c in n_feas) and dense == 0
    out(f"| Minimum-fuel guidance to the pad center | {'no feasible t_f' if ok else 'A PLAN WAS FOUND'}: "
        f"{n_feas[True][1]}/{n_feas[True][2]} search solves feasible with certify=True, "
        f"{n_feas[False][1]}/{n_feas[False][2]} with certify=False, {dense}/121 on an extra sweep |")
    out(f"| Stage 1: minimum landing error d* | **{d_star:.4f} m** |")
    out(f"| Corresponding time of flight t_f | **{sol.tgo:.3f} s** |")
    out(f"| Stage 2: touchdown | x_N = {sol.p[-1, 0]:.4f} m (d* + {1e3 * (sol.landing_error - d_star):.1f} mm), "
        f"y_N = {sol.p[-1, 1]:.1e} m, v_N = ({sol.v[-1, 0]:.1e}, {sol.v[-1, 1]:.1e}) m/s |")
    out(f"| Fuel consumed (plan) | **{1e3 * sol.fuel:.2f} g** of {1e3 * FUEL_B:.0f} g (the whole tank) |")
    out(f"| Stage 2 certificate | max relative gap {max_rel_gap(sol):.1e} ({'certified' if is_lossless(sol) else 'NOT certified'}) |")
    out(f"| Simulated ('accel') | lands at x = {sim['x_final'][0]:.4f} m, y = {sim['x_final'][1]:.1e} m, "
        f"speed {sim['final_vel_err']:.1e} m/s, fuel {1e3 * sim['fuel']:.2f} g, thrust violation "
        f"{sim['thrust_violation']:.3f} N, glide violation {1e3 * glide_violation(sim['traj'], TAN_GAMMA):.2f} mm |")
    out(f"| Guidance time (stage 1 search + stage 2) | {t_guid:.2f} s |")
    out(f"| Same with certify=False | d* = {d_nc:.4f} m at t_f = {sol_nc.tgo:.3f} s, but the stage-2 plan has max "
        f"relative gap {max_rel_gap(sol_nc):.1e} ({'certified' if is_lossless(sol_nc) else 'not certified'}) |")
    out()


# ------------------------------------------------------------------------------------------ Question 3.3
def benchmark(certify):
    prob = LanderSOCP(P)
    info = {}

    def key(x0, m0):
        return tuple(np.round(np.r_[x0, m0], 6))

    def guidance(x0, m0):
        sol, path = solve_min_fuel(prob, x0, m0, certify=certify)[0], "min-fuel"
        if sol is None:
            sol, path = solve_min_landing_error(P, x0, m0, certify=certify)[0], "two-stage"
        info[key(x0, m0)] = (sol, path)
        return sol

    def d_star_fn(x0, m0):
        return solve_min_landing_error(P, x0, m0, certify=certify)[1]

    rows = run_b1(guidance, d_star_fn)
    for row, case in zip(rows, B1_CASES):
        sol, path = info.get(key(case[:4], P.m_dry + case[4]), (None, "-"))
        row.update(sol=sol, path=path)
        if sol is not None:
            rel = sol.relaxation_gap / sol.sigma
            T = np.exp(sol.z[:-1]) * np.linalg.norm(sol.u, axis=1)
            h, v, lands = real_engine(sol)
            row.update(tgo=sol.tgo, rel_gap=float(rel.max()), n_lossy=int((rel > 1e-4).sum()), T_min=float(T.min()),
                       h_real=h, v_real=v, lands_real=lands)
    return rows


def table_off(rows):
    out("## Question 3.3: Benchmark B1 with certify=False")
    out()
    out("| Case | Guidance | t_f (s) | Max rel. gap | Lossy intervals | Min ||T_k|| (N) | Thrust viol. (N) | "
        "Landed (run_b1) | Real engine: height at t_f (cm) | Real engine: speed (cm/s) |")
    out("|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        out(f"| {r['case']} | {r['path']} | {r['tgo']:.3f} | {r['rel_gap']:.1e} | {r['n_lossy']} | {r['T_min']:.2f} | "
            f"{r['viol_T']:.3f} | {'yes' if r['landed'] else 'no'} | {100 * r['h_real']:.1f} | {100 * r['v_real']:.1f} |")
    lossy = [r for r in rows if r["rel_gap"] > 1e-4]
    out()
    out(f"Lossy plans (relative gap > 1e-4): {len(lossy)}/20, cases {[r['case'] for r in lossy]}; max relative gap "
        f"{max(r['rel_gap'] for r in rows):.3f}; lossy intervals per lossy plan: "
        f"{min(r['n_lossy'] for r in lossy)}-{max(r['n_lossy'] for r in lossy)}; smallest planned thrust "
        f"{min(r['T_min'] for r in rows):.2f} N (rho1 = {P.rho1} N, rho1 cos(theta_max) = "
        f"{P.rho1 * np.cos(np.radians(30)):.2f} N)")
    out(f"Provided simulator: {sum(r['landed'] for r in rows)}/20 flagged landed, max thrust violation "
        f"{max(r['viol_T'] for r in rows):.2f} N")
    out(f"Real engine (||T|| clipped to [rho1, rho2]): {sum(r['lands_real'] for r in rows)}/20 land; lossy plans end "
        f"{100 * min(r['h_real'] for r in lossy):.1f}-{100 * max(r['h_real'] for r in lossy):.1f} cm above the "
        f"touchdown point")
    out()


def table_on(rows):
    out("## Question 3.3: Benchmark B1 with certify=True (summary table)")
    out()
    out("| Case | Guidance | t_f (s) | Landed | Miss d_land (m) | d* (m) | Fuel (g) | Thrust viol. V_T (N) | "
        "Glide viol. V_gs (mm) | Max rel. gap | Guidance time (s) |")
    out("|---|---|---|---|---|---|---|---|---|---|---|")
    for r in rows:
        ds = f"{r['d_star']:.3f}" if r["d_star"] is not None else "-"
        out(f"| {r['case']} | {r['path']} | {r['tgo']:.3f} | {'yes' if r['landed'] else 'no'} | {r['d_land']:.3f} | {ds} | "
            f"{1e3 * r['fuel']:.2f} | {r['viol_T']:.3f} | {1e3 * r['viol_gs']:.2f} | {r['rel_gap']:.1e} | "
            f"{r['t_solve']:.3f} |")
    ok = [r for r in rows if r["ok"]]
    reach = [r for r in rows if r["reachable"]]
    out()
    out(f"Landed {sum(r['landed'] for r in rows)}/20 ({sum(r['landed'] for r in reach)}/{len(reach)} on the pad center, "
        f"{sum(r['landed'] for r in rows if not r['reachable'])}/{20 - len(reach)} within d* + 5 cm); "
        f"{sum(r['rel_gap'] <= 1e-4 for r in ok)}/20 certified (max relative gap {max(r['rel_gap'] for r in ok):.1e})")
    out(f"Fuel: mean {1e3 * np.mean([r['fuel'] for r in ok]):.2f} g (min {1e3 * min(r['fuel'] for r in ok):.2f}, "
        f"max {1e3 * max(r['fuel'] for r in ok):.2f}); max thrust violation {max(r['viol_T'] for r in ok):.4f} N; "
        f"max glide violation {1e3 * max(r['viol_gs'] for r in ok):.3f} mm")
    out(f"Guidance time: median {np.median([r['t_solve'] for r in rows]):.3f} s, max {max(r['t_solve'] for r in rows):.3f} s "
        f"(case 0 includes the one-time compilation)")
    out(f"Real engine (||T|| clipped to [rho1, rho2]): {sum(r['lands_real'] for r in ok)}/20 land; largest height at t_f "
        f"{100 * max(abs(r['h_real']) for r in ok):.2f} cm, largest speed {100 * max(r['v_real'] for r in ok):.2f} cm/s")
    out()


def main():
    case_b()
    rows_off = benchmark(certify=False)
    table_off(rows_off)
    rows_on = benchmark(certify=True)
    table_on(rows_on)
    os.makedirs(os.path.join(ROOT, "figures"), exist_ok=True)
    with open(os.path.join(ROOT, "figures", "q32_q33_tables.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")
    print("  -> figures/q32_q33_tables.md")


if __name__ == "__main__":
    main()
