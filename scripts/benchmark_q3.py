"""Question 3.3: official B1 scoring and saved acceleration-mode trajectories.

The supplied run_b1 and simulator remain unchanged. Their landing flag checks
touchdown position/speed, not actuator feasibility; report both separately.
"""
import json
import platform
from importlib.metadata import version

import numpy as np

from lander.lcvx import LanderSOCP, is_lossless, solve_min_fuel, solve_min_landing_error
from lander.params import P
from lander.pointmass import B1_CASES, B1_UNREACHABLE, run_b1, simulate
from scripts.run_q3 import write_csv


def state_key(x0, m0):
    return tuple(np.r_[x0, m0])


class BenchmarkGuidance:
    """Same policy for every case: minimum fuel, then minimum-error fallback."""

    def __init__(self, certify, n_grid=25, tol=0.02):
        self.certify, self.n_grid, self.tol = certify, n_grid, tol
        self.planner = LanderSOCP()
        self.records = {}

    def __call__(self, x0, m0):
        key = state_key(x0, m0)
        record = {"solution": None, "method": "fuel", "d_star": None, "exception": None}
        self.records[key] = record
        try:
            sol, evaluations = solve_min_fuel(self.planner, x0, m0, n_grid=self.n_grid,
                                               tol=self.tol, certify=self.certify)
            record["fuel_evaluations"] = evaluations
            if sol is None:
                record["method"] = "two_stage"
                sol, error, evaluations = solve_min_landing_error(
                    P, x0, m0, n_grid=self.n_grid, tol=self.tol, certify=self.certify)
                record["d_star"], record["error_evaluations"] = error, evaluations
            record["solution"] = sol
        except Exception as exc:
            # run_b1 catches exceptions; retain them so implementation bugs cannot
            # silently masquerade as infeasible cases in the saved report.
            record["exception"] = f"{type(exc).__name__}: {exc}"
            raise
        print(f"  case {len(self.records) - 1:02d}: {record['method']}, "
              f"plan={'yes' if sol is not None else 'no'}, "
              f"certified={is_lossless(sol) if sol is not None else False}", flush=True)
        return sol


def summarize(rows):
    successful = [row for row in rows if row["ok"]]
    return {
        "cases": len(rows), "plans_found": len(successful),
        "official_landed": sum(row["landed"] for row in rows),
        "certified_plans": sum(row["certified"] for row in successful),
        "lossy_cases": [row["case"] for row in successful if not row["certified"]],
        "mean_fuel_kg": float(np.mean([row["fuel"] for row in successful])) if successful else None,
        "total_fuel_kg": float(sum(row["fuel"] for row in successful)),
        "max_sampled_thrust_violation_N": max((row["viol_T"] for row in successful), default=None),
        "max_sampled_glide_violation_m": max((row["viol_gs"] for row in successful), default=None),
        "max_relative_gap": max((row["relative_gap"] for row in successful), default=None),
        "total_guidance_time_s": sum(row["t_solve"] for row in rows),
        "median_guidance_time_s": float(np.median([row["t_solve"] for row in rows])),
        "max_guidance_time_s": max(row["t_solve"] for row in rows),
    }


def run_benchmark(out):
    out.mkdir(parents=True, exist_ok=True)
    print("B1: certified reference miss distances for cases 17-19", flush=True)
    references, reference_by_state = {}, {}
    for i in B1_UNREACHABLE:
        case = B1_CASES[i]
        m0 = P.m_dry + case[4]
        sol, error, _ = solve_min_landing_error(P, case[:4], m0, tol=2e-4)
        if sol is None or not np.isfinite(error):
            raise RuntimeError(f"No certified reference landing for B1 case {i}")
        references[i] = {"d_star_m": error, "time_s": sol.tgo, "certified": is_lossless(sol)}
        reference_by_state[state_key(case[:4], m0)] = error

    summary = {
        "question": "3.3", "N": 40, "n_grid": 25, "time_tolerance_s": 0.02,
        "certificate_relative_tolerance": 1e-4, "simulation_substeps": 40,
        "reference_error_time_tolerance_s": 2e-4, "reference_errors": references,
        "cases": [case.tolist() for case in B1_CASES],
        "versions": {name: version(name) for name in ("numpy", "scipy", "cvxpy", "clarabel", "matplotlib")},
        "python": platform.python_version(), "platform": platform.platform(),
        "notes": [
            "Official landing checks touchdown position/speed; actuator violations are separate fields.",
            "Both modes use the same certified reference d_star for unreachable-case scoring.",
            "Guidance times include fuel search and any fallback, excluding simulation, diagnostics and reference setup.",
            "The fuel planner is reused across cases within each mode; the first case includes its compilation.",
        ],
    }
    all_rows, arrays, search_rows = {}, {}, []
    errors = []
    for certify in (False, True):
        label = "certified" if certify else "uncertified"
        print(f"B1: certify={certify}", flush=True)
        guidance = BenchmarkGuidance(certify)
        rows = run_b1(guidance, lambda x0, m0: reference_by_state[state_key(x0, m0)])
        for row, case in zip(rows, B1_CASES):
            i = row["case"]
            record = guidance.records[state_key(case[:4], P.m_dry + case[4])]
            if record["exception"]:
                errors.append(f"{label} case {i}: {record['exception']}")
            row.update(method=record["method"], certified=False, relative_gap=None,
                       time_of_flight_s=None, planned_fuel_kg=None,
                       mass_prediction_error_kg=None, min_simulated_thrust_N=None)
            for stage, key in (("fuel", "fuel_evaluations"), ("error", "error_evaluations")):
                for tgo, value in record.get(key, []):
                    search_rows.append({"mode": label, "case": i, "objective": stage,
                                        "time_s": tgo, "accepted_value": value if np.isfinite(value) else None})
            sol = record["solution"]
            if sol is None:
                continue
            sim = simulate(sol)
            row.update(certified=is_lossless(sol), relative_gap=float(np.max(sol.relaxation_gap / sol.sigma)),
                       time_of_flight_s=sol.tgo, planned_fuel_kg=sol.fuel,
                       mass_prediction_error_kg=float(sim["x_final"][4] - sol.m[-1]),
                       min_simulated_thrust_N=float(sim["thrust"].min()))
            prefix = f"{label}_{i:02d}_"
            for name in ("t", "p", "v", "z", "u", "sigma"):
                arrays[prefix + name] = getattr(sol, name)
            arrays[prefix + "accel_traj"], arrays[prefix + "accel_thrust"] = sim["traj"], sim["thrust"]
            if certify and not is_lossless(sol):
                errors.append(f"certified mode returned a lossy plan for case {i}")
        # Keep failure rows rectangular rather than relying on run_b1's shorter failure schema.
        fields = list(dict.fromkeys(key for row in rows for key in row))
        rows = [{key: row.get(key) for key in fields} for row in rows]
        write_csv(out / f"b1_{label}.csv", rows)
        all_rows[label] = rows
        summary[label] = summarize(rows)
        print(f"  official landings: {summary[label]['official_landed']}/20; "
              f"certified plans: {summary[label]['certified_plans']}/20", flush=True)

    candidates = [row for row in all_rows["uncertified"] if row["ok"] and not row["certified"]]
    if candidates:
        example = max(candidates, key=lambda row: row["viol_T"])
        i = example["case"]
        u, sigma = arrays[f"uncertified_{i:02d}_u"], arrays[f"uncertified_{i:02d}_sigma"]
        gap = (sigma - np.linalg.norm(u, axis=1)) / sigma
        k = int(np.argmax(gap))
        summary["lossy_example"] = {
            "case": i, "selection": "largest thrust violation in the supplied uncertified simulation",
            "node_of_max_relative_gap": k, "relative_gap": float(gap[k]),
            "u_m_s2": u[k].tolist(), "sigma_m_s2": float(sigma[k]),
            "tilt_constraint_residual_m_s2": float(u[k, 1] - sigma[k] * np.cos(np.pi / 6)),
            "lossy_nodes": np.flatnonzero(gap > 1e-4).tolist(),
            "min_simulated_thrust_N": example["min_simulated_thrust_N"],
            "thrust_violation_N": example["viol_T"],
        }
    summary["errors"] = errors
    np.savez_compressed(out / "b1_trajectories.npz", **arrays)
    write_csv(out / "b1_searches.csv", search_rows)
    (out / "b1_summary.json").write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    if errors:
        raise RuntimeError("B1 encountered implementation errors: " + "; ".join(errors))
    print(f"B1 results saved in {out}", flush=True)
    return all_rows, summary
