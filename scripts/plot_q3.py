"""Render saved Q3 results: python plot_q3.py --case a|b|b1|all (no optimization)."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from lander.style import C, apply


def read_csv(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def save_figure(fig, output, name):
    for extension in ("pdf", "png"):
        fig.savefig(output / f"{name}.{extension}")
    plt.close(fig)


def plot_case_a(results, output):
    output.mkdir(parents=True, exist_ok=True)
    a = json.loads((results / "case_a_summary.json").read_text(encoding="utf-8"))
    apply()
    plt.rcParams.update({"font.size": 9, "axes.titlesize": 9, "axes.labelsize": 9,
                         "xtick.labelsize": 8, "ytick.labelsize": 8, "legend.fontsize": 7.5})

    with np.load(results / "case_a.npz", allow_pickle=False) as data:
        t, p, u, z, sigma = (data[name] for name in ("t", "p", "u", "z", "sigma"))
        fig, axes = plt.subplots(2, 2, figsize=(6.3, 3.8), layout="constrained")
        xx = np.linspace(-8, 1, 100)
        ax = axes[0, 0]
        ax.plot(xx, abs(xx), "--", color=C["ink2"], lw=1, label="Glide boundary")
        ax.plot(p[:, 0], p[:, 1], color=C["blue"], label="Trajectory")
        ax.scatter(*p[0], color=C["blue"], s=12, label="Start", zorder=4)
        ax.scatter(0, 0, color=C["aqua"], marker="*", s=40, label="Target", zorder=4)
        ax.set(xlabel="$x$ (m)", ylabel="$y$ (m)", title="(a) Descent trajectory")
        ax.set_aspect("equal", adjustable="datalim")
        ax.legend(loc="upper right")
        ax = axes[0, 1]
        thrust = np.linalg.norm(u, axis=1) * np.exp(z[:-1])
        ax.stairs(thrust, t, baseline=None, color=C["blue"], label="Planned thrust")
        ax.axhline(a["rho1_N"], ls="--", color=C["orange"], lw=1,
                   label=r"$\rho_1$")
        ax.axhline(a["rho2_N"], ls="--", color=C["violet"], lw=1,
                   label=r"$\rho_2$")
        ax.set(xlabel="Time (s)", ylabel=r"$\|T_k\|_2$ (N)", title="(b) Nodal thrust magnitude")
        ax.legend(loc="center left")
        ax = axes[1, 0]
        ax.plot(t[:-1], sigma - np.linalg.norm(u, axis=1), ".-", color=C["aqua"], lw=1, ms=2,
                label="Nodal gap")
        ax.ticklabel_format(axis="y", style="sci", scilimits=(0, 0))
        ax.set(xlabel="Time (s)", ylabel=r"$\sigma_k-\|u_k\|_2$ (m/s$^2$)", title="(c) Relaxation gap")
        ax.legend(loc="upper right")
        rows = read_csv(results / "case_a_fuel_profile.csv")
        times = np.array([float(row["time_s"]) for row in rows])
        fuel = np.array([1000 * float(row["fuel_kg"]) if row["fuel_kg"] else np.nan for row in rows])
        ax = axes[1, 1]
        ax.plot(times, fuel, ".-", color=C["blue"], lw=1.2, ms=2, label="Planned fuel")
        ax.scatter(a["time_of_flight_s"], 1000 * a["planned_fuel_kg"], marker="*", color=C["aqua"], s=45,
                   label="Selected optimum", zorder=4)
        invalid = ~np.isfinite(fuel)
        ax.plot(times[invalid], np.full(invalid.sum(), 0.97), "|", color=C["ink2"],
                transform=ax.get_xaxis_transform(), ms=3, label="Infeasible times")
        ax.set(xlabel="Flight time (s)", ylabel="Fuel (g)", title="(d) Fuel versus flight time", xlim=(0.5, 20))
        ax.legend(loc="lower right")
        save_figure(fig, output, "q3_case_a_report")



def plot_case_b(results, output):
    output.mkdir(parents=True, exist_ok=True)
    apply()
    summary = json.loads((results / "case_b_summary.json").read_text(encoding="utf-8"))
    fig, axes = plt.subplots(1, 2, figsize=(8.7, 3.9), layout="constrained")
    with np.load(results / "case_b.npz", allow_pickle=False) as data:
        p = data["stage2_p"]
        touchdown = p[-1, 0]
        ax = axes[0]
        xx = np.linspace(p[:, 0].min() - 1, 1, 200)
        ax.plot(xx, np.abs(xx - touchdown), "--", color=C["ink2"],
                label="Cone at actual touchdown")
        ax.plot(p[:, 0], p[:, 1], color=C["blue"], label="Stage 2 trajectory")
        ax.scatter(*p[0], color=C["blue"], s=25, zorder=4)
        ax.scatter(touchdown, 0, marker="o", s=35, color=C["aqua"], zorder=4, label="Touchdown")
        ax.scatter(0, 0, marker="*", s=100, color=C["red"], zorder=4, label="Unreachable pad")
        ax.annotate("", xy=(0, 0.5), xytext=(touchdown, 0.5),
                    arrowprops={"arrowstyle": "<->", "color": C["ink2"]})
        ax.text(touchdown / 2, 0.85, f"Miss: {summary['stage2_landing_error_m']:.3f} m",
                ha="center", fontsize=8)
        ax.set(xlabel="Horizontal position (m)", ylabel="Altitude (m)",
               title="Certified off-target soft landing", ylim=(-0.3, 10))
        ax.set_aspect("equal", adjustable="box")
        ax.legend(loc="upper right", fontsize=7)

    with (results / "case_b_search.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    times = np.array([float(row["time_s"]) for row in rows])
    errors = np.array([float(row["accepted_error_m"]) if row["accepted_error_m"] else np.nan
                       for row in rows])
    accepted = np.isfinite(errors)
    ax = axes[1]
    ax.plot(times, errors, ".-", color=C["blue"], lw=1, label="Accepted Stage 1 solves")
    ax.scatter(summary["time_of_flight_s"], summary["minimum_error_m"], marker="*", s=100,
               color=C["aqua"], zorder=4, label=r"Selected $d^*$")
    ax.plot(times[~accepted], np.full((~accepted).sum(), 0.98), "|", color=C["ink2"],
            transform=ax.get_xaxis_transform(), ms=5, label="Rejected (top marks)")
    ax.set(xlim=(times[accepted].min() - 0.15, times[accepted].max() + 0.05),
           xlabel="Time of flight (s)", ylabel="Stage 1 landing error (m)",
           title="Minimum-error time search")
    ax.legend(fontsize=7)
    fig.suptitle(f"Case B: $d^*$ = {summary['minimum_error_m']:.3f} m, "
                 f"{summary['time_of_flight_s']:.3f} s, "
                 f"{1000 * summary['stage2_fuel_kg']:.2f} g of fuel")
    save_figure(fig, output, "case_b_guidance")
    print(f"Saved Case B PDF figure and PNG preview in {output}")


def plot_b1(results, output):
    output.mkdir(parents=True, exist_ok=True)
    a = json.loads((results / "case_a_summary.json").read_text(encoding="utf-8"))
    with (results / "b1_certified.csv").open(newline="", encoding="utf-8") as stream:
        certified = list(csv.DictReader(stream))
    with (results / "b1_uncertified.csv").open(newline="", encoding="utf-8") as stream:
        unchecked = list(csv.DictReader(stream))
    example_case = int(max(unchecked, key=lambda row: float(row["viol_T"]))["case"])
    apply()
    with np.load(results / "b1_trajectories.npz", allow_pickle=False) as data:
        with plt.rc_context({"font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
                             "xtick.labelsize": 7.5, "ytick.labelsize": 7.5,
                             "legend.fontsize": 7.5}):
            def b1_figure(nrows, ncols, figsize, name):
                fig, axes = plt.subplots(nrows, ncols, figsize=figsize, layout="constrained")
                if nrows == 3:
                    fig.get_layout_engine().set(h_pad=0.065)
                for rows, color, marker, label in ((unchecked, C["orange"], "x", "certify=False"),
                                                   (certified, C["blue"], "o", "certify=True")):
                    axes[0].semilogy([int(row["case"]) for row in rows],
                                      [float(row["relative_gap"]) for row in rows], linestyle="none",
                                      marker=marker, color=color, mfc="none", ms=3, label=label)
                axes[0].axhline(1e-4, color=C["ink2"], ls="--", lw=1, label=r"Threshold $10^{-4}$")
                axes[0].set(xlabel="Case ID", ylabel="Maximum relative gap", title="(a) Nodal certificates",
                            xticks=[0, 5, 10, 15, 19], ylim=(1e-8, 0.5))
                axes[0].legend(loc="lower left", handlelength=1.5, labelspacing=0.3)
                prefix = f"uncertified_{example_case:02d}_"
                t = data[prefix + "t"]
                thrust = data[prefix + "accel_thrust"]
                fine_t = np.linspace(0, t[-1], len(thrust), endpoint=False)
                axes[1].plot(fine_t, thrust, color=C["blue"], label=r"Simulated $\|T\|_2$")
                gamma = data[prefix + "sigma"] * np.exp(data[prefix + "z"][:-1])
                axes[1].stairs(gamma, t, color=C["ink2"], baseline=None, lw=1, label=r"Planned $\Gamma_k$")
                axes[1].axhline(a["rho1_N"], color=C["orange"], ls="--", lw=0.8, label=r"Minimum $\rho_1$")
                axes[1].set(xlabel="Time (s)", ylabel="Thrust (N)",
                            title=f"(b) Case {example_case}: certify=False")
                axes[1].legend(loc="upper left", handlelength=1.5, labelspacing=0.3)

                # Fixed-Gamma cross-section, normalized by Gamma: the chord's interior
                # is admitted by the relaxation, while the original set is the arc.
                theta = np.radians(a["theta_max_deg"])
                x = np.linspace(-np.sin(theta), np.sin(theta), 200)
                chord = np.cos(theta)
                arc = np.sqrt(1.0 - x * x)
                ax = axes[2]
                ax.fill_between(x, chord, arc, color=C["ink2"], alpha=0.13)
                ax.plot(x, arc, color=C["blue"], lw=1.5)
                ax.plot([x[0], x[-1]], [chord, chord], color=C["orange"], lw=1.5)
                ax.scatter(0, chord, color=C["red"], s=18, zorder=5)
                ax.text(0, 1.015, "Original arc", color=C["blue"], ha="center", va="bottom")
                ax.text(0, 0.94, "Relaxed cap", color=C["ink2"], ha="center", va="center")
                ax.text(0, chord + 0.020, "Flat chord", color=C["orange"], ha="center", va="bottom")
                ax.annotate("Lossy midpoint", xy=(0, chord), xytext=(0, 0.825),
                            color=C["red"], ha="center", va="bottom",
                            arrowprops={"arrowstyle": "-", "color": C["red"], "lw": 0.6})
                ax.set(xlabel=r"$T_x/\Gamma$", ylabel=r"$T_y/\Gamma$", title=r"(c) Fixed $\Gamma=\rho_1$",
                       xlim=(-0.6, 0.6), ylim=(0.815, 1.045), xticks=[-0.5, 0, 0.5],
                       yticks=[0.85, 0.9, 1.0])
                if nrows == 3:
                    axes[0].set_ylim(1e-10, 0.5)
                    axes[0].yaxis.label.set_fontsize(7.5)
                    with plt.rc_context({"savefig.bbox": None}):
                        save_figure(fig, output, name)
                else:
                    save_figure(fig, output, name)

            b1_figure(1, 3, (6.3, 2.5), "q3_b1_report")
            b1_figure(3, 1, (2.1, 4.6), "q3_b1_report_column")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=("a", "b", "b1", "all"), default="a")
    parser.add_argument("--results", type=Path, default=Path("results/q3"))
    parser.add_argument("--output", type=Path, default=Path("figures/q3"))
    args = parser.parse_args()
    if args.case in ("a", "all"):
        plot_case_a(args.results, args.output)
    if args.case in ("b", "all"):
        plot_case_b(args.results, args.output)
    if args.case in ("b1", "all"):
        plot_b1(args.results, args.output)


if __name__ == "__main__":
    main()
