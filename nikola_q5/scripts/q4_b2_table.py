"""Question 4: compare the cascade controller with the two baselines on Benchmark B2.

First run the benchmark for the three policies (from the starter_kit folder, inside the conda env):
    python -m lander.evaluate --policy lander.controllers:make_cascade --benchmark b2 --n 100 --out results/b2_cascade.json
    python -m lander.evaluate --policy submissions/baseline_heuristic.py --benchmark b2 --n 100 --out results/b2_heuristic.json
    python -m lander.evaluate --policy submissions/baseline_ppo.py --benchmark b2 --n 100 --out results/b2_ppo.json
then
    python scripts/q4_b2_table.py
The tables are printed and saved to results/b2_comparison.md, the figure to figures/q4_b2_comparison.pdf/.png.
"""
import json
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
sys.path.insert(0, ROOT)
from lander.params import P                                     # noqa: E402
from lander.style import C, apply                               # noqa: E402

POLICIES = [("cascade", "LCvx cascade"), ("heuristic", "Heuristic"), ("ppo", "PPO")]
COLORS = {"cascade": C["blue"], "heuristic": C["orange"], "ppo": C["aqua"]}
CONDITIONS = ["nominal", "heavy", "light", "gusty", "storm"]
OUTCOMES = ["success", "off_pad", "hazard", "crash", "hard", "out", "timeout"]
G_PER_S = 1e3 * P.alpha * P.F                                    # grams of propellant per second of full thrust
LINES = []


def out(text=""):
    print(text)
    LINES.append(text)


def load():
    data = {}
    for key, _ in POLICIES:
        path = os.path.join(ROOT, "results", f"b2_{key}.json")
        if os.path.exists(path):
            with open(path) as f:
                data[key] = json.load(f)["episodes"]
        else:
            print(f"missing {path}: run the benchmark first")
    return data


def stats(rows):
    succ = [r for r in rows if r["outcome"] == "success"]
    return dict(n=len(rows), success=len(succ) / len(rows),
                fuel=np.mean([r["fuel"] for r in succ]) if succ else np.nan,
                vy=np.mean([abs(r["vy_td"]) for r in succ]) if succ else np.nan,
                t=np.mean([r["t"] for r in succ]) if succ else np.nan,
                ms=np.mean([r["policy_ms"] for r in rows]), score=np.mean([r["score"] for r in rows]),
                outcomes={o: sum(r["outcome"] == o for r in rows) for o in OUTCOMES})


def main():
    data = load()
    keys = [k for k, _ in POLICIES if k in data]
    names = dict(POLICIES)
    S = {k: {c: stats([r for r in data[k] if r["scenario"] == c]) for c in CONDITIONS} for k in keys}
    A = {k: stats(data[k]) for k in keys}

    head = "| Condition | " + " | ".join(names[k] for k in keys) + " |"
    sep = "|---|" + "---|" * len(keys)
    out("### Success rate (100 seeds per condition)")
    out()
    out(head)
    out(sep)
    for c in CONDITIONS:
        out(f"| {c} | " + " | ".join(f"{100 * S[k][c]['success']:.0f}%" for k in keys) + " |")
    out("| **all 500** | " + " | ".join(f"**{100 * A[k]['success']:.1f}%**" for k in keys) + " |")
    out()
    out(f"### Fuel per successful landing (seconds of full thrust; x {G_PER_S:.0f} = grams)")
    out()
    out(head)
    out(sep)
    for c in CONDITIONS:
        out(f"| {c} | " + " | ".join("-" if np.isnan(S[k][c]["fuel"]) else
                                    f"{S[k][c]['fuel']:.2f} s ({G_PER_S * S[k][c]['fuel']:.0f} g)" for k in keys) + " |")
    out("| **all** | " + " | ".join(f"**{A[k]['fuel']:.2f} s ({G_PER_S * A[k]['fuel']:.0f} g)**" for k in keys) + " |")
    out()
    out("### Computation time, touchdown speed, flight time, score (all 500 episodes)")
    out()
    out("| Metric | " + " | ".join(names[k] for k in keys) + " |")
    out(sep)
    out("| Policy time per control step (mean) | " + " | ".join(f"{A[k]['ms']:.2f} ms" for k in keys) + " |")
    for c in CONDITIONS:
        out(f"| ... {c} | " + " | ".join(f"{S[k][c]['ms']:.2f} ms" for k in keys) + " |")
    out("| Touchdown speed, successes (mean abs vy) | " + " | ".join(f"{A[k]['vy']:.2f} m/s" for k in keys) + " |")
    out("| Flight time, successes (mean) | " + " | ".join(f"{A[k]['t']:.1f} s" for k in keys) + " |")
    out("| Leaderboard-style score (mean) | " + " | ".join(f"{A[k]['score']:.1f}" for k in keys) + " |")
    out()
    out("### Outcomes over all 500 episodes")
    out()
    out("| Outcome | " + " | ".join(names[k] for k in keys) + " |")
    out(sep)
    for o in OUTCOMES:
        if any(A[k]["outcomes"][o] for k in keys):
            out(f"| {o} | " + " | ".join(str(A[k]["outcomes"][o]) for k in keys) + " |")
    out()
    out("### Failures per condition (outcome: count)")
    out()
    out(head)
    out(sep)
    for c in CONDITIONS:
        cells = []
        for k in keys:
            fails = {o: n for o, n in S[k][c]["outcomes"].items() if o != "success" and n}
            cells.append(", ".join(f"{o} {n}" for o, n in fails.items()) or "none")
        out(f"| {c} | " + " | ".join(cells) + " |")

    with open(os.path.join(ROOT, "results", "b2_comparison.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(LINES) + "\n")
    print("  -> results/b2_comparison.md")

    # figure: success rate and fuel per condition, one marker per policy
    apply()
    fig, axs = plt.subplots(1, 2, figsize=(6.5, 2.4), gridspec_kw=dict(wspace=0.3))
    x = np.arange(len(CONDITIONS))
    dx = {k: d for k, d in zip(keys, np.linspace(-0.18, 0.18, len(keys)))}
    for k in keys:
        axs[0].plot(x + dx[k], [100 * S[k][c]["success"] for c in CONDITIONS], ls="none", marker="o", ms=6,
                    color=COLORS[k], mec="white", mew=1.0, zorder=3)
        axs[1].plot(x + dx[k], [G_PER_S * S[k][c]["fuel"] for c in CONDITIONS], ls="none", marker="o", ms=6,
                    color=COLORS[k], mec="white", mew=1.0, zorder=3)
    for ax, lab, title in zip(axs, ("success rate (%)", "fuel per landing (g)"),
                              ("(a) Success rate", "(b) Fuel per successful landing")):
        ax.set_xticks(x)
        ax.set_xticklabels(CONDITIONS, fontsize=7.5)
        ax.set_xlim(-0.5, len(CONDITIONS) - 0.5)
        ax.grid(axis="x", visible=False)
        ax.set_ylabel(lab)
        ax.set_title(title, loc="left")
    axs[0].set_ylim(-5, 105)
    fig.subplots_adjust(bottom=0.28)
    fig.legend(handles=[Line2D([], [], ls="none", marker="o", ms=6, color=COLORS[k], mec="white", label=names[k])
                        for k in keys], loc="lower center", bbox_to_anchor=(0.5, 0.0), ncol=len(keys))
    for ext in ("pdf", "png"):
        fig.savefig(os.path.join(ROOT, "figures", f"q4_b2_comparison.{ext}"))
    print("  -> figures/q4_b2_comparison.pdf / .png")


if __name__ == "__main__":
    main()
