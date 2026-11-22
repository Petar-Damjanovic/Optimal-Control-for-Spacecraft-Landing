"""Reproducible Q3 experiments: python run_q3.py --case a|b|b1|all.

Save numerical results first; scripts.plot_q3 renders them without solving again.
Case A covers Q3.1, Case B covers Q3.2, and Benchmark B1 covers Q3.3.
"""
import argparse
import csv
import json
import platform
import time
from importlib.metadata import version
from pathlib import Path

import numpy as np

from lander.lcvx import LanderSOCP, is_lossless, solve_min_fuel, solve_min_landing_error, tgo_bounds
from lander.nonconvex import nonconvex_baseline
from lander.params import P
from lander.pointmass import glide_violation, simulate


CASE_A = np.array([-6.0, 10.0, -2.0, -1.0])
CASE_B = np.array([-6.0, 9.0, -6.0, 0.0])


def write_csv(path, rows):
    if rows:
        with path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


def nodal_residuals(sol, planner, x0=CASE_A, m0=P.m_wet):
    """Recompute default-angle, zero-wind ground constraints in SI units.

    Do not use planner.prob.constraints here: the planner's parameters may describe
    the last search evaluation rather than the selected best flight time.
    For off-target modes, terminal position checks altitude; the error bound is
    checked separately rather than treating the allowed miss as a violation.
    """
    dt = sol.tgo / planner.N
    acc = sol.u + [0.0, planner.g]
    mass_lo = m0 - P.alpha * P.rho2 * sol.t
    mass_hi = m0 - P.alpha * P.rho1 * sol.t
    dz = sol.z[:-1] - np.log(mass_lo[:-1])
    thrust = np.linalg.norm(sol.thrust, axis=1)
    violation = lambda value: float(max(0.0, np.max(value)))
    terminal_x = float(planner.xt.value) if planner.mode == "fuel" else sol.p[-1, 0]
    residuals = {
        "position_dynamics_m": float(np.max(np.abs(np.diff(sol.p, axis=0) - dt * sol.v[:-1]
                                                     - 0.5 * dt**2 * acc))),
        "velocity_dynamics_m_s": float(np.max(np.abs(np.diff(sol.v, axis=0) - dt * acc))),
        "log_mass_dynamics": float(np.max(np.abs(np.diff(sol.z) + P.alpha * dt * sol.sigma))),
        "initial_position_m": float(np.max(np.abs(sol.p[0] - x0[:2]))),
        "initial_velocity_m_s": float(np.max(np.abs(sol.v[0] - x0[2:]))),
        "initial_log_mass": float(abs(sol.z[0] - np.log(m0))),
        "terminal_position_m": float(np.linalg.norm(sol.p[-1] - [terminal_x, 0.0])),
        "terminal_velocity_m_s": float(np.linalg.norm(sol.v[-1])),
        "thrust_soc_m_s2": violation(np.linalg.norm(sol.u, axis=1) - sol.sigma),
        "taylor_lower_m_s2": violation(P.rho1 / mass_lo[:-1] * (1 - dz + 0.5 * dz**2) - sol.sigma),
        "taylor_upper_m_s2": violation(sol.sigma - P.rho2 / mass_lo[:-1] * (1 - dz)),
        "log_mass_lower": violation(np.log(mass_lo) - sol.z),
        "log_mass_upper": violation(sol.z - np.log(mass_hi)),
        "dry_mass_kg": violation(P.m_dry - sol.m),
        "tilt_m_s2": violation(sol.sigma * np.cos(np.pi / 6) - sol.u[:, 1]),
        "glide_slope_m": violation(np.abs(sol.p[:, 0] - sol.p[-1, 0])
                                   - (sol.p[:, 1] - sol.p[-1, 1])),
        "physical_thrust_lower_N": violation(P.rho1 - thrust),
        "physical_thrust_upper_N": violation(thrust - P.rho2),
    }
    if planner.mode == "fuel_with_error_bound":
        residuals["landing_error_bound_m"] = violation(sol.landing_error - planner.dmax.value)
    return residuals


def run_case_a(out, profile_points=25, baseline=True):
    out.mkdir(parents=True, exist_ok=True)
    print("Case A: certified minimum-fuel search (N=40)", flush=True)
    planner = LanderSOCP()
    t0 = time.perf_counter()
    sol, evaluations = solve_min_fuel(planner, CASE_A)
    search_time = time.perf_counter() - t0
    if sol is None or not is_lossless(sol):
        raise RuntimeError("Case A did not produce a certified solution")
    residuals = nodal_residuals(sol, planner)
    # Separate numerical solution checks from continuous-time discretization effects.
    if max(residuals.values()) > 1e-4:
        raise RuntimeError(f"Case A constraint residual exceeds tolerance: {residuals}")
    if not (2.8 < sol.tgo < 3.0 and 0.154 < sol.fuel < 0.158):
        raise RuntimeError("Case A differs materially from the assignment's reference")

    summary = {
        "question": "3.1", "case": "A", "N": planner.N,
        "x0": CASE_A.tolist(), "m0_kg": P.m_wet, "g_m_s2": -10.0,
        "gamma_deg": 45.0, "theta_max_deg": 30.0,
        "rho1_N": P.rho1, "rho2_N": P.rho2,
        "time_of_flight_s": sol.tgo, "planned_fuel_kg": sol.fuel,
        "certified": is_lossless(sol), "certificate_relative_tolerance": 1e-4,
        "max_relative_relaxation_gap": float(np.max(sol.relaxation_gap / sol.sigma)),
        "search_wall_time_s": search_time, "search_evaluations": len(evaluations),
        "nodal_residuals": residuals,
        "versions": {name: version(name) for name in ("numpy", "scipy", "cvxpy", "clarabel", "matplotlib")},
        "python": platform.python_version(), "platform": platform.platform(),
    }
    arrays = {name: getattr(sol, name) for name in ("t", "p", "v", "z", "u", "sigma")}
    simulation_rows = []
    for mode in ("accel", "thrust"):
        sim = simulate(sol, mode=mode)
        simulation_rows.append({
            "mode": mode, "final_position_error_m": sim["final_pos_err"],
            "final_velocity_error_m_s": sim["final_vel_err"], "fuel_kg": sim["fuel"],
            "sampled_thrust_violation_N": sim["thrust_violation"],
            "sampled_glide_violation_m": glide_violation(sim["traj"], 1.0),
        })
        arrays[f"{mode}_traj"], arrays[f"{mode}_thrust"] = sim["traj"], sim["thrust"]
    summary["simulations"] = simulation_rows
    np.savez_compressed(out / "case_a.npz", **arrays)
    write_csv(out / "case_a_simulation.csv", simulation_rows)
    write_csv(out / "case_a_search.csv", [
        {"time_s": t, "accepted_fuel_kg": fuel if np.isfinite(fuel) else None}
        for t, fuel in evaluations
    ])

    print("Case A: fuel-versus-time sweep", flush=True)
    profile = []
    grid = np.unique(np.r_[np.linspace(*tgo_bounds(P, CASE_A), profile_points), sol.tgo])
    for tgo in grid:
        sample = planner.solve(CASE_A, tgo)
        profile.append({
            "time_s": float(tgo), "socp_feasible": sample is not None,
            "certified": sample is not None and is_lossless(sample),
            "fuel_kg": sample.fuel if sample is not None else None,
            "max_relative_gap": float(np.max(sample.relaxation_gap / sample.sigma))
            if sample is not None else None,
        })
    write_csv(out / "case_a_fuel_profile.csv", profile)

    if baseline:
        print("Case A: N=20 SOCP and 12 SLSQP initial guesses at the same flight time", flush=True)
        comparison = []
        planner20 = LanderSOCP(N=20)
        for label in ("SOCP first solve", "SOCP cached solve"):
            sample = planner20.solve(CASE_A, sol.tgo)
            comparison.append({
                "method": label, "run": 0, "converged": sample is not None,
                "feasible": sample is not None and is_lossless(sample),
                "fuel_kg": sample.fuel if sample is not None else None,
                "time_s": sample.solve_time if sample is not None else None,
            })
        runs = nonconvex_baseline(CASE_A, sol.tgo, N=20, n_starts=12, seed=0)
        comparison += [{"method": "SLSQP", "run": i, "converged": run["converged"],
                        "feasible": run["feasible"], "fuel_kg": run["fuel"], "time_s": run["time"]}
                       for i, run in enumerate(runs)]
        write_csv(out / "case_a_solver_comparison.csv", comparison)
        summary["solver_comparison"] = {
            "N": 20, "fixed_time_s": sol.tgo, "slsqp_seed": 0, "runs": comparison,
            "slsqp_converged": sum(run["converged"] for run in runs),
            "slsqp_feasible": sum(run["feasible"] for run in runs),
            "note": "SOCP first solve includes CVXPY compilation; cached solve reuses it. "
                    "SLSQP uses the supplied force-hold discretization. Compare reported kg, "
                    "not internal scaled objectives. Neither time includes the flight-time search.",
        }

    (out / "case_a_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                                              encoding="utf-8")
    print(f"PASS: tf={sol.tgo:.6f} s, fuel={1000 * sol.fuel:.3f} g, "
          f"relative gap={summary['max_relative_relaxation_gap']:.3g}", flush=True)
    print(f"Results saved in {out}", flush=True)


def run_case_b(out):
    out.mkdir(parents=True, exist_ok=True)
    m0, n_grid, tolerance = P.m_dry + 0.17, 25, 2e-4
    print("Case B: checking pad-center infeasibility without certificate filtering", flush=True)
    pad_planner = LanderSOCP()
    pad, pad_search = solve_min_fuel(pad_planner, CASE_B, m0, certify=False)
    # A denser independent sweep corroborates the coarse search's failure.
    pad_sweep = []
    for tgo in np.linspace(*tgo_bounds(P, CASE_B, m0), 121):
        sample = pad_planner.solve(CASE_B, tgo, m0)
        pad_sweep.append({"time_s": float(tgo), "socp_feasible": sample is not None})
    if pad is not None or any(row["socp_feasible"] for row in pad_sweep):
        raise RuntimeError("Case B unexpectedly has a pad-center solution")
    write_csv(out / "case_b_pad_sweep.csv", pad_sweep)

    print("Case B: two-stage minimum-error guidance", flush=True)
    t0 = time.perf_counter()
    sol, d_star, evaluations = solve_min_landing_error(P, CASE_B, m0, n_grid=n_grid, tol=tolerance)
    wall_time = time.perf_counter() - t0
    if sol is None or not is_lossless(sol):
        raise RuntimeError("Case B did not produce a certified two-stage plan")
    stage1 = LanderSOCP(mode="error")
    closest = stage1.solve(CASE_B, sol.tgo, m0)
    if closest is None or not is_lossless(closest) or abs(closest.landing_error - d_star) > 1e-5:
        raise RuntimeError("Stage 1 could not be reproduced at the selected flight time")
    stage2 = LanderSOCP(mode="fuel_with_error_bound")
    stage2.dmax.value = d_star + 0.001
    residuals = nodal_residuals(sol, stage2, CASE_B, m0)
    # Physical force residuals are in N, unlike the normalized thrust constraints.
    # A numerically certified (not identically zero-gap) relaxation can leave a
    # small nodal force deficit; retain it in the output and check it explicitly.
    tolerances = {key: 1e-3 if key.startswith("physical_thrust_") else 1e-4 for key in residuals}
    failed = {key: value for key, value in residuals.items() if value > tolerances[key]}
    if failed or sol.fuel > 0.17 + 1e-6:
        raise RuntimeError(f"Case B plan violates a nodal constraint: {failed}")
    if sol.fuel > closest.fuel + 1e-6:
        raise RuntimeError("Stage 2 used more fuel than the reproduced Stage 1 plan")

    # Check search resolution against a different coarse grid, rather than only
    # comparing the two stages at one candidate time.
    refined, refined_d, _ = solve_min_landing_error(P, CASE_B, m0, n_grid=65, tol=tolerance)
    if refined is None or abs(refined_d - d_star) > 0.001:
        raise RuntimeError("Case B minimum error is sensitive to the coarse search grid")
    summary = {
        "question": "3.2", "case": "B", "N": 40, "x0": CASE_B.tolist(),
        "m0_kg": m0, "fuel_budget_kg": 0.17, "g_m_s2": -10.0,
        "gamma_deg": 45.0, "theta_max_deg": 30.0,
        "pad_center_solution_found": False, "pad_search_certify": False,
        "pad_search_evaluations": len(pad_search), "pad_sweep_evaluations": len(pad_sweep),
        "search_n_grid": n_grid, "search_tolerance_s": tolerance,
        "search_evaluations": len(evaluations), "two_stage_wall_time_s": wall_time,
        "minimum_error_m": d_star, "time_of_flight_s": sol.tgo,
        "stage1_fuel_kg": closest.fuel, "stage2_fuel_kg": sol.fuel,
        "stage2_landing_error_m": sol.landing_error, "stage2_touchdown_x_m": float(sol.p[-1, 0]),
        "error_margin_m": 0.001, "stage2_error_bound_m": d_star + 0.001,
        "stage1_certified": is_lossless(closest), "stage2_certified": is_lossless(sol),
        "max_relative_relaxation_gap": float(np.max(sol.relaxation_gap / sol.sigma)),
        "nodal_residuals": residuals, "nodal_residual_tolerances": tolerances,
        "search_validation": {"n_grid": 65, "tolerance_s": tolerance,
                              "minimum_error_m": refined_d, "time_of_flight_s": refined.tgo,
                              "difference_m": abs(refined_d - d_star)},
        "versions": {name: version(name) for name in ("numpy", "scipy", "cvxpy", "clarabel", "matplotlib")},
        "python": platform.python_version(), "platform": platform.platform(),
    }
    arrays = {f"{stage}_{name}": getattr(plan, name)
              for stage, plan in (("stage1", closest), ("stage2", sol))
              for name in ("t", "p", "v", "z", "u", "sigma")}
    sim = simulate(sol)
    arrays["accel_traj"], arrays["accel_thrust"] = sim["traj"], sim["thrust"]
    summary["simulation"] = {
        "mode": "accel", "landing_error_to_pad_m": float(abs(sim["x_final"][0])),
        "position_error_to_planned_touchdown_m": sim["final_pos_err"],
        "final_velocity_error_m_s": sim["final_vel_err"], "fuel_kg": sim["fuel"],
        "sampled_thrust_violation_N": sim["thrust_violation"],
        "sampled_glide_violation_m": glide_violation(sim["traj"], 1.0),
    }
    if sim["final_pos_err"] > 1e-5 or sim["final_vel_err"] > 1e-5:
        raise RuntimeError("Case B simulation does not reproduce the planned soft touchdown")
    np.savez_compressed(out / "case_b.npz", **arrays)
    write_csv(out / "case_b_search.csv", [
        {"time_s": t, "accepted_error_m": error if np.isfinite(error) else None}
        for t, error in evaluations
    ])
    (out / "case_b_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n",
                                              encoding="utf-8")
    print(f"PASS: d*={d_star:.6f} m, tf={sol.tgo:.6f} s, fuel={1000 * sol.fuel:.3f} g; "
          f"Stage 2 miss={sol.landing_error:.6f} m (includes 1 mm allowance)", flush=True)
    print(f"Results saved in {out}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("a", "b", "b1", "all"), default="a")
    parser.add_argument("--output", type=Path, default=Path("results/q3"))
    parser.add_argument("--profile-points", type=int, default=25,
                        help="fuel-profile grid points (default: 25, matching the coarse search)")
    parser.add_argument("--skip-baseline", action="store_true", help="omit the slower 12-start SLSQP comparison")
    args = parser.parse_args()
    if args.profile_points < 3:
        parser.error("--profile-points must be at least 3")
    if args.case in ("a", "all"):
        run_case_a(args.output, args.profile_points, baseline=not args.skip_baseline)
    if args.case in ("b", "all"):
        run_case_b(args.output)
    if args.case in ("b1", "all"):
        from scripts.benchmark_q3 import run_benchmark
        run_benchmark(args.output)


if __name__ == "__main__":
    main()
