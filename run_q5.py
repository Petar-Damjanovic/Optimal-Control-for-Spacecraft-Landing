"""Q5 evaluation and one-component-at-a-time ablations, from the project root.

python run_q5.py --split train --n 20 --variant all
python run_q5.py --split validation --n 20
The policy receives no seed or evaluator-only information.
"""
import argparse
import csv
import hashlib
import json
import os
import platform
from pathlib import Path

from lander.evaluate import evaluate, summarize
from lander.scenarios import SCENARIOS


SOURCES = {"full": "submission.py", "no_robust": "lander.challenge:make_no_robust",
           "no_hazards": "lander.challenge:make_no_hazards"}


def summarize_saved(folder):
    """Recompute comparison tables without rerunning any policy."""
    names = ("train_full", "train_no_robust", "train_no_hazards", "validation_full", "public_package")
    batches, table = {}, []
    for name in names:
        path = folder / f"{name}.json"
        if not path.is_file():
            continue
        payload = json.loads(path.read_text())
        summary = summarize(payload["episodes"])
        batches[name] = summary
        groups = dict(summary["per_scenario"], All=summary["overall"])
        for sid, values in groups.items():
            table.append(dict(batch=name, scenario=sid, episodes=values["n"],
                              score=values["score"], success_rate=values["success"],
                              hazard_rate=values["hazard"], crash_rate=values["crash"],
                              off_pad_rate=values["off_pad"], timeout_rate=values["timeout"],
                              fuel_success_g=80 * values["fuel_success"], policy_ms=values["policy_ms"]))
    if not table:
        raise FileNotFoundError("No completed Q5 experiments found")
    with (folder / "comparison.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(table[0]))
        writer.writeheader()
        writer.writerows(table)
    (folder / "summary.json").write_text(json.dumps(batches, indent=2) + "\n", encoding="utf-8")
    print(f"Summarized {len(batches)} completed batches in {folder}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--split", choices=("train", "validation", "public"), default="train")
    parser.add_argument("--n", type=int, default=20)
    parser.add_argument("--seed-start", type=int, default=None,
                        help="first allowed training seed for a separate holdout batch")
    parser.add_argument("--variant", choices=(*SOURCES, "all"), default="full")
    parser.add_argument("--scenarios", default=None)
    parser.add_argument("--processes", type=int, default=2)
    parser.add_argument("--output", type=Path, default=Path("results/q5"))
    parser.add_argument("--summarize", action="store_true", help="summarize completed saved batches without solving")
    args = parser.parse_args()
    if args.summarize:
        summarize_saved(args.output)
        return
    if not 1 <= args.n <= 100:
        parser.error("--n must be between 1 and 100 for these disjoint experiment batches")
    start, count = (0, args.n) if args.split == "train" else (100, args.n)
    if args.seed_start is not None:
        start = args.seed_start
    if start < 0 or start + count > 1000:
        parser.error("seed batch must stay within the permitted training seeds 0--999")
    if args.split == "public":
        if args.seed_start is not None:
            parser.error("public seeds are fixed by the evaluator")
        start, count = 1000, 10
        if args.variant != "full":
            parser.error("Ablations are evaluated on training/validation seeds, not public seeds")
    seeds = list(range(start, start + count))
    scenarios = list(SCENARIOS) if args.scenarios is None else args.scenarios.split(",")
    if any(sid not in SCENARIOS for sid in scenarios):
        parser.error("Unknown scenario")
    args.output.mkdir(parents=True, exist_ok=True)
    variants = list(SOURCES) if args.variant == "all" else [args.variant]
    for variant in variants:
        print(f"{args.split}: {variant}, {len(scenarios)} scenarios x {count} seeds", flush=True)
        hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest()
                  for p in (Path("submission.py"), Path("lander/challenge.py"))}
        rows = evaluate(SOURCES[variant], seeds, scenarios, processes=args.processes)
        summary = summarize(rows)
        if any(hashlib.sha256(Path(path).read_bytes()).hexdigest() != value for path, value in hashes.items()):
            raise RuntimeError("Policy source changed during evaluation; rerun the frozen version")
        payload = dict(split=args.split, variant=variant, seeds=seeds, source_sha256=hashes,
                       python=platform.python_version(), processes=args.processes,
                       thread_environment={name: os.environ.get(name) for name in
                                           ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS")},
                       summary=summary, episodes=rows)
        path = args.output / f"{args.split}_{variant}.json"
        path.write_text(json.dumps(payload, indent=2, default=float) + "\n", encoding="utf-8")
        for sid, values in summary["per_scenario"].items():
            print(f"  {sid}: score {values['score']:.2f}, success {values['success']:.2f}, "
                  f"hazard {values['hazard']:.2f}, time {values['policy_ms']:.2f} ms", flush=True)
        print(f"  Overall: {summary['overall']}; saved {path}", flush=True)


if __name__ == "__main__":
    main()
