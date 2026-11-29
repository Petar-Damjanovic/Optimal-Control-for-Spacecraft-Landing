"""Figures for Question 3 (Phase 1, point-mass lander).

Run from the starter_kit folder, inside the activated conda env:
    python scripts/q3_plots.py
Everything is written to figures/, each figure as PDF (for the report) and PNG (for a quick look):
  q31_caseA        Case A: trajectory with the glide-slope cone and the thrust vectors, thrust magnitude with
                   rho1 and rho2, nodal relaxation gap with the certificate limit           (Question 3.1)
  q31_fuel_vs_tf   Case A: optimal fuel versus time of flight, whole search interval and zoom (Question 3.1)
  q31_actuation    Case A: distance between the plan and the simulated flight, "accel" and "thrust" modes
                                                                                             (Question 3.1)
  q32_caseB        Case B: stage-1 landing error versus time of flight, final trajectory    (Question 3.2)
  q33_b1_gaps      Benchmark B1: largest relative relaxation gap per case, certify off and on (Question 3.3)
  q33_lossy_case   Benchmark B1: the worst uncertified plan, and what happens when it is flown by an engine
                   that respects rho1 <= ||T|| <= rho2                                       (Question 3.3)
The numbers quoted in the report are printed and saved to figures/q3_numbers.txt.
"""
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.params import P                                                        # noqa: E402
from lander.lcvx import (LanderSOCP, solve_min_fuel, solve_min_landing_error,      # noqa: E402
                         is_lossless, tgo_bounds)
from lander.pointmass import simulate, run_b1, B1_CASES, B1_UNREACHABLE            # noqa: E402
from lander.style import C, apply                                                  # noqa: E402

OUT = os.path.join(ROOT, "figures")
G = -10.0
TAN_GAMMA = np.tan(np.radians(45.0))
COS_THETA = np.cos(np.radians(30.0))
CASE_A = np.array([-6.0, 10.0, -2.0, -1.0])     # Question 3.1: (x, y, vx, vy), full tank
CASE_B = np.array([-6.0, 9.0, -6.0, 0.0])       # Question 3.2: (x, y, vx, vy), 0.17 kg of fuel
FUEL_B = 0.17
DASH = (0, (4, 3))                               # dashed lines are limits and thresholds only
INFEAS = "#ebe9e3"                               # neutral fill for infeasible regions
CRITICAL = "#d03b3b"                             # status color: a physical limit is violated
NUMBERS = []


# ------------------------------------------------------------------------------------------ helpers
def note(text=""):
    print(text)
    NUMBERS.append(text)


def save(fig, name):
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(OUT, f"{name}.{ext}"))
    plt.close(fig)
    print(f"  -> figures/{name}.pdf / .png")


def sci(x, digits=1):
    """Mathtext scientific notation, e.g. 5.5\\times10^{-6}."""
    e = int(np.floor(np.log10(abs(x))))
    return rf"{x / 10 ** e:.{digits}f}\times10^{{{e}}}"


def planned_states(sol, n_sub=20):
    """Planned position and velocity between the nodes. With u_k constant on each interval (zero-order hold),
    v is affine and r is a parabola in time (Question 2.1). Returns arrays at the times i * dt / n_sub."""
    N, dt = len(sol.u), sol.tgo / len(sol.u)
    s = np.linspace(0.0, dt, n_sub, endpoint=False)[:, None]
    g = np.array([0.0, G])
    r = [sol.p[k] + s * sol.v[k] + 0.5 * s ** 2 * (sol.u[k] + g) for k in range(N)]
    v = [sol.v[k] + s * (sol.u[k] + g) for k in range(N)]
    return np.vstack(r + [sol.p[-1:]]), np.vstack(v + [sol.v[-1:]])


def step(values):
    """Repeat the last value, so that ax.step(t, step(values), where='post') holds each value on its interval."""
    return np.r_[values, values[-1]]


def spans(t, mask):
    """[(a, b)] covering the runs of consecutive True in mask, extended halfway to the neighbouring samples."""
    out, i, n = [], 0, len(t)
    while i < n:
        if mask[i]:
            j = i
            while j + 1 < n and mask[j + 1]:
                j += 1
            a = t[i] if i == 0 else 0.5 * (t[i - 1] + t[i])
            b = t[j] if j == n - 1 else 0.5 * (t[j] + t[j + 1])
            out.append((a, b))
            i = j + 1
        else:
            i += 1
    return out


def draw_glide_cone(ax, apex, xlim, ylim):
    """Shade the region outside the glide-slope cone y - y_N >= tan(gamma) |x - x_N| (apex at the touchdown)."""
    xs = np.linspace(xlim[0], xlim[1], 400)
    yb = apex[1] + TAN_GAMMA * np.abs(xs - apex[0])
    ax.fill_between(xs, ylim[0], np.minimum(yb, ylim[1]), color=INFEAS, lw=0, zorder=0)
    ax.plot(xs, yb, color=C["ink2"], lw=0.8, zorder=1)
    ax.set_xlim(*xlim)
    ax.set_ylim(*ylim)


def draw_start_and_pad(ax, start):
    ax.plot(*start, "o", color=C["ink"], ms=4, zorder=6)
    ax.annotate("start", start, xytext=(-6, 5), textcoords="offset points", ha="right", fontsize=8,
                color=C["ink2"])
    ax.plot([-0.5, 0.5], [0, 0], color=C["ink"], lw=3, solid_capstyle="butt", zorder=6)
    ax.annotate("pad", (0.5, 0), xytext=(4, 0), textcoords="offset points", va="center", fontsize=8,
                color=C["ink2"])


def sweep(prob, x0, m0, ts, key):
    """Solve at every tgo in ts: arrays (tgo, key(solution) or nan, feasible, certified)."""
    res = []
    for tg in ts:
        sol = prob.solve(x0, tg, m0)
        res.append((tg, np.nan, False, False) if sol is None else (tg, key(sol), True, is_lossless(sol)))
    t, val, feas, cert = (np.array(c) for c in zip(*res))
    return t.astype(float), val.astype(float), feas.astype(bool), cert.astype(bool)


def draw_sweep(ax, t, val, feas, cert):
    for a, b in spans(t, ~feas):
        ax.axvspan(a, b, color=INFEAS, lw=0, zorder=0)
    ax.plot(t[cert], val[cert], color=C["blue"], lw=1.6, zorder=3)
    bad = feas & ~cert
    if bad.any():
        ax.plot(t[bad], val[bad], ls="none", marker="o", ms=4, mfc="white", mec=C["orange"], mew=1.2, zorder=4)
    ax.set_xlim(t[0], t[-1])


SWEEP_HANDLES = [Line2D([], [], color=C["blue"], lw=1.6, label="certified (lossless)"),
                 Line2D([], [], ls="none", marker="o", ms=4, mfc="white", mec=C["orange"], mew=1.2,
                        label="feasible, not certified"),
                 Patch(facecolor=INFEAS, edgecolor=C["ink2"], lw=0.6, label="infeasible")]
OPT_HANDLE = Line2D([], [], ls="none", marker="o", ms=6, mfc=C["ink"], mec="white", label="selected by the search")


def max_rel_gap(sol):
    return float(np.max(sol.relaxation_gap / np.maximum(sol.sigma, 1e-9)))


def simulate_clipped(sol, n_sub=40):
    """Fly a plan with an engine that cannot leave [rho1, rho2]: the commanded thrust m(t) u_k keeps its direction
    but its magnitude is clipped to the admissible range (same RK4 scheme as lander.pointmass.simulate)."""
    N, dt = len(sol.u), sol.tgo / len(sol.u)
    h = dt / n_sub
    x = np.r_[sol.p[0], sol.v[0], np.exp(sol.z[0])]
    gv = np.array([0.0, G])

    def f(x, k):
        T = sol.u[k] * x[4]
        n = np.linalg.norm(T)
        T = T * np.clip(n, P.rho1, P.rho2) / max(n, 1e-12)
        return np.r_[x[2:4], T / x[4] + gv, -P.alpha * np.linalg.norm(T)]

    traj = [x.copy()]
    for k in range(N):
        for _ in range(n_sub):
            k1 = f(x, k)
            k2 = f(x + 0.5 * h * k1, k)
            k3 = f(x + 0.5 * h * k2, k)
            k4 = f(x + h * k3, k)
            x = x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            traj.append(x.copy())
    return np.array(traj)


# ------------------------------------------------------------------------------------------ Question 3.1
def fig_case_a(sol):
    t, N = sol.t, len(sol.u)
    T = np.linalg.norm(sol.thrust, axis=1)
    fig = plt.figure(figsize=(6.5, 3.9))
    gs = fig.add_gridspec(2, 2, width_ratios=[1, 1.1], wspace=0.4, hspace=0.6)

    # (a) trajectory, glide-slope cone and thrust vectors
    ax = fig.add_subplot(gs[:, 0])
    path, _ = planned_states(sol)
    draw_glide_cone(ax, sol.p[-1], (min(path[:, 0].min(), 0.0) - 1.6, 3.0), (-1.0, path[:, 1].max() + 1.4))
    ax.plot(path[:, 0], path[:, 1], color=C["blue"], lw=1.6, zorder=3)
    k = np.arange(0, N, 2)
    ax.quiver(sol.p[k, 0], sol.p[k, 1], sol.thrust[k, 0], sol.thrust[k, 1], angles="xy", scale_units="xy",
              scale=P.rho2 / 1.5, color=C["orange"], width=0.006, headwidth=3.5, headlength=4,
              headaxislength=3.5, zorder=4)
    draw_start_and_pad(ax, sol.p[0])
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("(a) Trajectory", loc="left")

    # (b) thrust magnitude with the admissible range [rho1, rho2]
    ax = fig.add_subplot(gs[0, 1])
    for val, lab, x, ha, va, dy in ((P.rho2, r"$\rho_2 = 87$ N", 0.03, "left", "bottom", 1.5),
                                    (P.rho1, r"$\rho_1 = 43.5$ N", 0.97, "right", "top", -1.5)):
        ax.axhline(val, color=C["ink2"], lw=0.9, ls=DASH, zorder=1)
        ax.text(x * t[-1], val + dy, lab, ha=ha, va=va, fontsize=8, color=C["ink2"])
    ax.step(t, step(T), where="post", color=C["blue"], lw=1.6, zorder=3)
    ax.set_xlim(0, t[-1])
    ax.set_ylim(30, 100)
    ax.set_ylabel(r"$\|T_k\|$ (N)")
    ax.set_title("(b) Thrust magnitude", loc="left")
    ax_b = ax

    # (c) nodal relaxation gap and the certificate limit 1e-4 sigma_k
    ax = fig.add_subplot(gs[1, 1], sharex=ax_b)
    gap = sol.relaxation_gap
    lim = 1e-4 * sol.sigma
    ax.step(t, step(lim), where="post", color=C["ink2"], lw=0.9, ls=DASH, zorder=1)
    ax.text(0.03 * t[-1], lim[0] / 1.8, r"certificate limit $10^{-4}\sigma_k$", fontsize=8, color=C["ink2"],
            va="top")
    tm = t[:-1] + 0.5 * (t[1] - t[0])
    ax.plot(tm, gap, ls="none", marker="o", ms=3, color=C["blue"], zorder=3)
    ax.set_yscale("log")
    lo = 10.0 ** (np.floor(np.log10(gap.min())) - 1)
    ax.set_ylim(lo, 1e-1)
    verdict = "certified" if is_lossless(sol) else "NOT certified"
    ax.text(0.03 * t[-1], lo * 1.5, rf"max relative gap ${sci(max_rel_gap(sol))}$: {verdict}", fontsize=8,
            color=C["ink2"], va="bottom")
    ax.set_xlabel("time (s)")
    ax.set_ylabel(r"$\sigma_k - \|u_k\|$ (m/s$^2$)")
    ax.set_title("(c) Relaxation gap", loc="left")
    plt.setp(ax_b.get_xticklabels(), visible=False)

    fig.legend(handles=[Line2D([], [], color=C["blue"], lw=1.6, label="planned path / thrust profile"),
                        Line2D([], [], color=C["orange"], lw=1.6, label=r"thrust $T_k$ (length $\propto\|T_k\|$)"),
                        Patch(facecolor=INFEAS, edgecolor=C["ink2"], lw=0.6, label="outside the glide-slope cone")],
               loc="upper center", bbox_to_anchor=(0.5, 0.0), ncol=3)
    save(fig, "q31_caseA")


def fig_fuel_vs_tf(prob, sol):
    t_lo, t_hi = tgo_bounds(P, CASE_A)
    full = sweep(prob, CASE_A, P.m_wet, np.linspace(t_lo, t_hi, 160), key=lambda s: 1e3 * s.fuel)
    zoom = sweep(prob, CASE_A, P.m_wet, np.linspace(max(t_lo, sol.tgo - 0.3), sol.tgo + 1.0, 131),
                 key=lambda s: 1e3 * s.fuel)
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.4), gridspec_kw=dict(wspace=0.28))
    for ax, res, title in zip(axs, (full, zoom), ("(a) Whole search interval", "(b) Near the optimum")):
        draw_sweep(ax, *res)
        ax.plot(sol.tgo, 1e3 * sol.fuel, "o", ms=6, mfc=C["ink"], mec="white", mew=1.5, zorder=5)
        ax.set_xlabel(r"time of flight $t_f$ (s)")
        ax.set_title(title, loc="left")
    axs[0].set_ylabel("optimal fuel (g)")
    axs[1].annotate(f"optimum: $t_f^* = {sol.tgo:.3f}$ s\nfuel {1e3 * sol.fuel:.1f} g", (sol.tgo, 1e3 * sol.fuel),
                    xytext=(0.04, 0.95), textcoords="axes fraction", ha="left", va="top", fontsize=8,
                    arrowprops=dict(arrowstyle="-", color=C["ink2"], lw=0.7, shrinkA=2, shrinkB=4))
    axs[0].legend(handles=SWEEP_HANDLES + [OPT_HANDLE], loc="upper left")
    save(fig, "q31_fuel_vs_tf")
    t, val, feas, cert = full
    note(f"Case A sweep over the search interval [{t_lo:.2f}, {t_hi:.2f}] s (160 samples): feasible for "
         f"t_f in [{t[feas].min():.2f}, {t[feas].max():.2f}] s, {int((feas & ~cert).sum())} of {int(feas.sum())} "
         f"feasible samples not certified, fuel at the longest feasible t_f {val[feas][-1]:.1f} g")
    tz, vz, fz, cz = zoom
    note(f"  shortest feasible t_f on the fine grid: {tz[fz].min():.3f} s with {vz[fz][0]:.2f} g; optimum "
         f"{sol.tgo:.3f} s with {1e3 * sol.fuel:.2f} g")
    slope = np.polyfit(t[cert & (t > 6)], val[cert & (t > 6)], 1)[0]
    note(f"  for t_f > 6 s the optimal fuel grows by {slope:.1f} g per extra second of flight")


def fig_actuation(sol):
    n_sub = 40
    rp, vp = planned_states(sol, n_sub)
    tt = np.linspace(0.0, sol.tgo, len(rp))
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.2), gridspec_kw=dict(wspace=0.3))
    note("Case A, plan flown open loop in the point-mass simulator (RK4, 40 substeps per interval):")
    handles = []
    for mode, col in (("accel", C["blue"]), ("thrust", C["orange"])):
        sim = simulate(sol, P, G, mode=mode, n_sub=n_sub)
        for ax, err in ((axs[0], np.linalg.norm(sim["traj"][:, :2] - rp, axis=1)),
                        (axs[1], np.linalg.norm(sim["traj"][:, 2:4] - vp, axis=1))):
            ax.plot(tt, np.where(err > 1e-12, err, np.nan), color=col, lw=1.6)
        lab = {"accel": r'"accel": $T(t) = m(t)\,u_k$', "thrust": r'"thrust": $T(t) = m_k\,u_k$'}[mode]
        handles.append(Line2D([], [], color=col, lw=1.6, label=lab))
        note(f"  {mode:6s}: terminal position error {sim['final_pos_err']:.3e} m, velocity error "
             f"{sim['final_vel_err']:.3e} m/s, fuel {1e3 * sim['fuel']:.2f} g (plan {1e3 * sol.fuel:.2f} g), "
             f"thrust violation {sim['thrust_violation']:.3f} N")
    for ax, lab, title in zip(axs, (r"$\|r_{\rm sim}(t) - r_{\rm plan}(t)\|$ (m)",
                                    r"$\|v_{\rm sim}(t) - v_{\rm plan}(t)\|$ (m/s)"),
                              ("(a) Position error", "(b) Velocity error")):
        ax.set_yscale("log")
        ax.set_xlim(0, sol.tgo)
        ax.set_ylim(1e-12, 1)
        ax.set_xlabel("time (s)")
        ax.set_ylabel(lab)
        ax.set_title(title, loc="left")
    fig.subplots_adjust(bottom=0.33)
    fig.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, 0.0), ncol=2)
    save(fig, "q31_actuation")


# ------------------------------------------------------------------------------------------ Question 3.2
def fig_case_b():
    m0 = P.m_dry + FUEL_B
    t_lo, t_hi = tgo_bounds(P, CASE_B, m0)
    prob_fuel = LanderSOCP(P)
    best, evals = solve_min_fuel(prob_fuel, CASE_B, m0)
    dense = sweep(prob_fuel, CASE_B, m0, np.linspace(t_lo, t_hi, 121), key=lambda s: s.fuel)
    note(f"Case B, minimum fuel: {'no feasible t_f' if best is None else 'FOUND a plan'} in the search "
         f"({len(evals)} solves); extra 121-point sweep of [{t_lo:.2f}, {t_hi:.2f}] s: {int(dense[2].sum())} "
         f"feasible samples")
    sol, d_star, _ = solve_min_landing_error(P, CASE_B, m0)
    note(f"Case B, two-stage guidance: d* = {d_star:.4f} m at t_f = {sol.tgo:.3f} s; stage 2: |x_N| = "
         f"{sol.landing_error:.4f} m, fuel {1e3 * sol.fuel:.2f} g of {1e3 * FUEL_B:.0f} g, certified "
         f"{is_lossless(sol)}")
    stage1 = LanderSOCP(P, mode="error")
    tc, _, fc, _ = sweep(stage1, CASE_B, m0, np.linspace(t_lo, t_hi, 151), key=lambda s: s.landing_error)
    a, b = max(t_lo, tc[fc].min() - 0.12), min(t_hi, tc[fc].max() + 0.12)
    res = sweep(stage1, CASE_B, m0, np.linspace(a, b, 141), key=lambda s: s.landing_error)
    note(f"  stage 1 is feasible only for t_f in about [{res[0][res[2]].min():.2f}, {res[0][res[2]].max():.2f}] s; "
         f"{int((res[2] & ~res[3]).sum())} of {int(res[2].sum())} feasible samples there are not certified")

    fig = plt.figure(figsize=(6.5, 2.7))
    gs = fig.add_gridspec(1, 2, width_ratios=[1, 1.05], wspace=0.3)
    ax = fig.add_subplot(gs[0])
    draw_sweep(ax, *res)
    ax.plot(sol.tgo, d_star, "o", ms=6, mfc=C["ink"], mec="white", mew=1.5, zorder=5)
    ax.annotate(f"$d^* = {d_star:.3f}$ m\nat $t_f = {sol.tgo:.3f}$ s", (sol.tgo, d_star), xytext=(0.5, 0.95),
                textcoords="axes fraction", ha="center", va="top", fontsize=8,
                arrowprops=dict(arrowstyle="-", color=C["ink2"], lw=0.7, shrinkA=2, shrinkB=4))
    ax.set_xlabel(r"time of flight $t_f$ (s)")
    ax.set_ylabel(r"stage 1: smallest $|x_N|$ (m)")
    ax.set_title(r"(a) Stage 1: landing error vs. $t_f$", loc="left")

    ax = fig.add_subplot(gs[1])
    path, _ = planned_states(sol)
    draw_glide_cone(ax, sol.p[-1], (path[:, 0].min() - 0.8, 2.0), (-1.6, path[:, 1].max() + 1.0))
    ax.plot(path[:, 0], path[:, 1], color=C["blue"], lw=1.6, zorder=3)
    draw_start_and_pad(ax, sol.p[0])
    ax.annotate("", (sol.p[-1, 0], -0.55), xytext=(0, -0.55),
                arrowprops=dict(arrowstyle="<->", color=C["ink"], lw=0.8, shrinkA=0, shrinkB=0))
    ax.text(0.5 * sol.p[-1, 0], -0.75, f"miss {sol.landing_error:.2f} m", ha="center", va="top", fontsize=8)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title("(b) Final trajectory (stage 2)", loc="left")
    fig.subplots_adjust(bottom=0.27)
    fig.legend(handles=SWEEP_HANDLES + [OPT_HANDLE], loc="lower center", bbox_to_anchor=(0.5, 0.0), ncol=4)
    save(fig, "q32_caseB")


# ------------------------------------------------------------------------------------------ Question 3.3
def run_benchmark(certify):
    prob = LanderSOCP(P)
    sols = {}

    def key(x0, m0):
        return tuple(np.round(np.r_[x0, m0], 6))

    def guidance(x0, m0):
        sol, _ = solve_min_fuel(prob, x0, m0, certify=certify)
        if sol is None:
            sol = solve_min_landing_error(P, x0, m0, certify=certify)[0]
        sols[key(x0, m0)] = sol
        return sol

    def d_star_fn(x0, m0):
        return solve_min_landing_error(P, x0, m0, certify=certify)[1]

    rows = run_b1(guidance, d_star_fn)
    for row, case in zip(rows, B1_CASES):
        row["sol"] = sols.get(key(case[:4], P.m_dry + case[4]))
        row["rel_gap"] = max_rel_gap(row["sol"]) if row["sol"] is not None else np.nan
    ok = [r for r in rows if r["ok"]]
    note(f"B1 certify={certify}: landed {sum(r['landed'] for r in rows)}/20, "
         f"{sum(r['rel_gap'] > 1e-4 for r in ok)} plans with relative gap > 1e-4 "
         f"(max {max(r['rel_gap'] for r in ok):.3g}), max thrust violation {max(r['viol_T'] for r in ok):.4f} N, "
         f"max glide violation {1e3 * max(r['viol_gs'] for r in ok):.3f} mm, "
         f"mean simulated fuel {1e3 * np.mean([r['fuel'] for r in ok]):.2f} g, "
         f"median guidance time {np.median([r['t_solve'] for r in rows]):.3f} s")
    return rows


def fig_b1_gaps(rows_off, rows_on):
    fig, ax = plt.subplots(figsize=(6.5, 2.4))
    cases = np.arange(len(B1_CASES))
    ax.axvspan(min(B1_UNREACHABLE) - 0.5, max(B1_UNREACHABLE) + 0.5, color=INFEAS, lw=0, zorder=0)
    ax.text(np.mean(B1_UNREACHABLE), 2e-9, "pad unreachable:\ntwo-stage guidance", ha="center", va="bottom",
            fontsize=8, color=C["ink2"])
    ax.axhline(1e-4, color=C["ink2"], lw=0.9, ls=DASH, zorder=1)
    ax.text(-0.6, 1.4e-4, r"certificate threshold $10^{-4}$", fontsize=8, color=C["ink2"], va="bottom")
    for rows, col, lab, dx in ((rows_off, C["orange"], "certify=False", -0.14),
                               (rows_on, C["blue"], "certify=True", 0.14)):
        g = np.array([r["rel_gap"] for r in rows])
        ax.plot(cases + dx, g, ls="none", marker="o", ms=5, color=col, mec="white", mew=1.0, label=lab, zorder=3)
    ax.set_yscale("log")
    ax.set_ylim(1e-9, 1)
    ax.set_xticks(cases)
    ax.set_xlim(-0.8, len(cases) - 0.2)
    ax.set_xlabel("B1 case")
    ax.set_ylabel(r"$\max_k\,(\sigma_k - \|u_k\|)/\sigma_k$")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="lower left", ncol=2)
    save(fig, "q33_b1_gaps")


def fig_lossy_case(rows_off):
    row = max((r for r in rows_off if r["ok"]), key=lambda r: r["viol_T"])
    i, sol = row["case"], row["sol"]
    t, N, dt = sol.t, len(sol.u), sol.tgo / len(sol.u)
    m = np.exp(sol.z[:-1])
    T = m * np.linalg.norm(sol.u, axis=1)            # thrust the engine must produce
    Gam = m * sol.sigma                              # the relaxed bound Gamma_k = m_k sigma_k
    rel = sol.relaxation_gap / sol.sigma
    lossy = [int(k) for k in np.where(rel > 1e-4)[0]]
    kw = int(np.argmax(rel))
    sim = simulate(sol, P, G, mode="accel")
    clip = simulate_clipped(sol)
    rp, vp = planned_states(sol, 40)
    tt = np.linspace(0.0, sol.tgo, len(rp))
    dy_cm = 100 * (clip[:, 1] - rp[:, 1])
    flat = bool(np.isclose(sol.thrust[kw, 1], P.rho1 * COS_THETA, atol=0.05))   # on the flat chord T_y = rho1 cos(theta)
    note(f"Lossy plan, B1 case {i} (certify=False): t_f = {sol.tgo:.3f} s, max relative gap {rel.max():.3f}, "
         f"lossy intervals {list(lossy)} of {N}; there T_k = ({sol.thrust[kw, 0]:.2f}, {sol.thrust[kw, 1]:.2f}) N, "
         f"||T_k|| = {T[kw]:.2f} N < rho1 = {P.rho1} N (rho1 cos(theta_max) = {P.rho1 * COS_THETA:.2f} N)")
    note(f"  provided simulator ('accel') flies it anyway: thrust violation {sim['thrust_violation']:.2f} N, "
         f"fuel {1e3 * sim['fuel']:.2f} g vs planned {1e3 * sol.fuel:.2f} g, terminal error {sim['final_pos_err']:.1e} m")
    note(f"  engine clipped to [rho1, rho2]: at t_f the lander is at ({clip[-1, 0]:.3f}, {clip[-1, 1]:.3f}) m with "
         f"velocity ({clip[-1, 2]:.3f}, {clip[-1, 3]:.3f}) m/s instead of ({sol.p[-1, 0]:.3f}, 0) m at rest")

    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.5), gridspec_kw=dict(wspace=0.32))
    for ax in axs:
        for k in lossy:
            ax.axvspan(t[k], t[k + 1], color=CRITICAL, alpha=0.16, lw=0, zorder=0)

    ax = axs[0]
    for val in (P.rho1, P.rho2):
        ax.axhline(val, color=C["ink2"], lw=0.9, ls=DASH, zorder=1)
    ax.text(0.03 * t[-1], P.rho2 + 1.5, r"$\rho_2$", fontsize=8, color=C["ink2"], va="bottom")
    ax.text(0.97 * t[-1], P.rho1 - 1.5, r"$\rho_1$", fontsize=8, color=C["ink2"], va="top", ha="right")
    ax.step(t, step(Gam), where="post", color=C["orange"], lw=3.6, alpha=0.55, zorder=3)
    ax.step(t, step(T), where="post", color=C["blue"], lw=1.4, zorder=4)
    what = "\n" + r"$T_{k,y} = \rho_1\cos\theta_{\max}$" if flat else ""
    ax.annotate(rf"$\|T_k\| = {T[kw]:.2f}$ N{what}", (t[kw] + 0.5 * dt, T[kw]), xytext=(0.42, 0.04),
                textcoords="axes fraction", ha="left", va="bottom", fontsize=8,
                arrowprops=dict(arrowstyle="-", color=C["ink2"], lw=0.7, shrinkA=2, shrinkB=3))
    ax.set_xlim(0, t[-1])
    ax.set_ylim(25, 100)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("thrust (N)")
    ax.set_title(f"(a) B1 case {i}, certify=False", loc="left")
    ax.legend(handles=[Line2D([], [], color=C["orange"], lw=3.6, alpha=0.55, label=r"relaxed $\Gamma_k = m_k\sigma_k$"),
                       Line2D([], [], color=C["blue"], lw=1.4, label=r"actual $\|T_k\| = m_k\|u_k\|$"),
                       Patch(facecolor=CRITICAL, alpha=0.16, label=r"lossy: $\|T_k\| < \rho_1$")],
              loc="center left", bbox_to_anchor=(0.0, 0.62))

    ax = axs[1]
    ax.axhline(0, color=C["ink2"], lw=0.8, zorder=1)
    ax.plot(tt, dy_cm, color=C["blue"], lw=1.6, zorder=3)
    ax.annotate(f"{dy_cm[-1]:.1f} cm above the pad at $t_f$,\nstill climbing at {100 * clip[-1, 3]:.1f} cm/s",
                (tt[-1], dy_cm[-1]), xytext=(0.04, 0.95), textcoords="axes fraction", ha="left", va="top",
                fontsize=8, arrowprops=dict(arrowstyle="-", color=C["ink2"], lw=0.7, shrinkA=2, shrinkB=3))
    ax.set_xlim(0, sol.tgo)
    ax.set_ylim(-2, max(20.0, 1.3 * dy_cm.max()))
    ax.set_xlabel("time (s)")
    ax.set_ylabel(r"$y_{\rm flown}(t) - y_{\rm plan}(t)$ (cm)")
    ax.set_title(r"(b) Flown with $\|T\| \geq \rho_1$ enforced", loc="left")
    save(fig, "q33_lossy_case")


# ------------------------------------------------------------------------------------------ main
def main():
    os.makedirs(OUT, exist_ok=True)
    apply()
    prob = LanderSOCP(P)
    sol, evals = solve_min_fuel(prob, CASE_A)
    T = np.linalg.norm(sol.thrust, axis=1)
    note(f"Case A: t_f* = {sol.tgo:.4f} s, planned fuel {1e3 * sol.fuel:.2f} g, max relative gap "
         f"{max_rel_gap(sol):.2e} (certified {is_lossless(sol)}), {len(evals)} solves in the search")
    note(f"  thrust: {np.sum(T < P.rho1 + 0.5)} intervals at rho1, {np.sum(T > P.rho2 - 0.5)} at rho2, "
         f"{np.sum((T >= P.rho1 + 0.5) & (T <= P.rho2 - 0.5))} in between (switch at t = "
         f"{sol.t[np.argmax(T > P.rho1 + 0.5)]:.3f} s)")
    fig_case_a(sol)
    fig_fuel_vs_tf(prob, sol)
    fig_actuation(sol)
    note()
    fig_case_b()
    note()
    rows_off = run_benchmark(certify=False)
    rows_on = run_benchmark(certify=True)
    fig_b1_gaps(rows_off, rows_on)
    fig_lossy_case(rows_off)
    with open(os.path.join(OUT, "q3_numbers.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(NUMBERS) + "\n")
    print("  -> figures/q3_numbers.txt")


if __name__ == "__main__":
    main()
