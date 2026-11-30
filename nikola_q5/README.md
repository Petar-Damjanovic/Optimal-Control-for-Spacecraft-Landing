# Question 5: final Codabench controller (v8)

Self-contained copy of the Question 5 work: it has its own `lander/` package (filled Q3/Q4 code) and does not use
the files at the repository root. Run everything from this folder.

```
pip install -r requirements.txt
python -m lander.evaluate --policy submissions/submission.py --split public     # 82.68, all 100 landed
```

## What is where

| Path | Content |
|---|---|
| `submissions/hazard_cascade.py` | `make_policy`: picks controller A or B from public map properties, per-map settings |
| `submissions/gcs_planner.py`, `hazard_geometry.py` | GCS corridors (convex regions, relaxation, rounding) and SCP half-planes |
| `submissions/wdro.py`, `wdro_errors.npz` | Wasserstein DR-CVaR margins and the tracking-error samples |
| `submissions/landing_mpc.py` | stochastic tube MPC of the final descent |
| `submissions/good_controller.py` | controller B (Petar's RobustLander), used in S05, S07, S08 |
| `dist/submission.zip` | the Codabench upload ZIP (built by `scripts/make_submission_zip.py`) |
| `scripts/` | validation (`q5_validate.py`), ablations (`q5_ablation_runs.py`, `q5_ablation_table.py`), unseen maps (`q5_new_scenarios.py`), figures |
| `results/` | v8 on seeds 0-199 and public, the ablations, unseen maps, baselines; write-ups in `q5_v5_report.md`, `tune_q5.md` |
| `report_Q5/` | LaTeX of Question 5 for the report, with its figures |

## Controller choice

```
B (RobustLander) if  rho1 / m_dry >= |g|  (no hover)  or  |g| > 11  or  hazards on both sides of the pad < 3.8 m apart
A (HazardCascade) otherwise
```

Results on seeds 0-199 (2000 episodes): 82.19, 5 failures. Unseen maps (renamed or mirrored): 81.3, 1 failure in 1000.
