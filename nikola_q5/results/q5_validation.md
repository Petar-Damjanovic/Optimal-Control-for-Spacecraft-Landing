## Mean score per scenario, training seeds (200 per scenario)

| Scenario | GCS + WDRO cascade (submitted) | GCS + WDRO, before the robustness fixes | SCP cascade (first version) | Tuned cascade (hazard-blind) | Q4 cascade | Heuristic | PPO |
|---|---|---|---|---|---|---|---|
| S01 Tranquility Base | 85.6 | 80.2 | 85.3 | 89.0 | 88.0 | 65.8 | 67.7 |
| S02 Crosswind Mesa | 77.2 | 77.2 | 68.4 | 77.2 | -11.3 | -74.6 | -50.0 |
| S03 Gusty Crater | 77.7 | 77.5 | 76.6 | 58.3 | 41.2 | -51.9 | -32.0 |
| S04 Spire Pass | 79.4 | 77.2 | 67.9 | -31.0 | -6.3 | -55.7 | -56.5 |
| S05 Canyon | 59.4 | 60.3 | 54.7 | -37.9 | -37.1 | -52.0 | -53.9 |
| S06 Plume | 81.6 | 79.1 | 81.0 | -53.1 | -53.2 | -51.2 | -51.8 |
| S07 Phobos Drift | 79.9 | 78.7 | 74.9 | 54.3 | 29.8 | -57.3 | -19.1 |
| S08 Heavy Ledge | 77.4 | 78.0 | 70.3 | 60.6 | 3.4 | 31.6 | -11.3 |
| S09 Boulder Field | 79.8 | 77.4 | 68.2 | 80.4 | 66.0 | -52.1 | -24.4 |
| S10 Storm Gauntlet | 72.7 | 65.5 | 60.0 | -56.2 | -53.9 | -54.4 | -54.4 |
| **overall** | **77.1** | **75.1** | **70.7** | **24.2** | **6.7** | **-35.2** | **-28.6** |

## Ablation, training seeds (200 per scenario): mean score / hazard-collision rate

| Scenario | submitted | no robust tightening | fixed 0.2 m margin instead of WDRO | SCP instead of GCS | no lateral-speed cap | no robustness fixes | no hazard avoidance |
|---|---|---|---|---|---|---|---|
| S01 | 85.6 / 0% | 86.2 / 0% | 86.2 / 0% | 86.2 / 0% | 86.0 / 0% | 81.0 / 0% | 89.0 / 0% |
| S02 | 77.2 / 2% | 76.9 / 3% | 78.2 / 2% | 77.5 / 2% | 64.4 / 10% | 76.4 / 0% | 77.2 / 2% |
| S03 | 77.7 / 4% | 77.8 / 4% | 77.7 / 4% | 78.4 / 4% | 75.1 / 6% | 78.3 / 1% | 58.3 / 20% |
| S04 | 79.4 / 0% | 80.1 / 0% | 79.0 / 0% | 79.2 / 0% | 68.0 / 0% | 77.2 / 0% | -31.0 / 82% |
| S05 | 59.4 / 11% | 57.9 / 12% | 58.4 / 12% | 60.2 / 10% | 53.9 / 14% | 57.0 / 10% | -37.9 / 88% |
| S06 | 81.6 / 0% | 81.7 / 0% | 81.6 / 0% | 81.3 / 0% | 77.6 / 0% | 79.0 / 0% | -53.1 / 100% |
| S07 | 79.9 / 0% | 76.2 / 0% | 75.4 / 0% | 77.8 / 2% | 80.2 / 0% | 75.9 / 1% | 54.3 / 2% |
| S08 | 77.4 / 0% | 76.9 / 0% | 76.9 / 0% | 76.9 / 0% | 71.0 / 2% | 77.5 / 0% | 60.6 / 17% |
| S09 | 79.8 / 0% | 80.0 / 0% | 80.0 / 0% | 80.0 / 0% | 70.4 / 0% | 77.1 / 0% | 80.4 / 2% |
| S10 | 72.7 / 0% | 70.0 / 2% | 70.3 / 1% | 72.8 / 0% | 69.4 / 2% | 68.1 / 0% | -56.2 / 98% |
| **all** | 77.1 / 2% | 76.4 / 2% | 76.4 / 2% | 77.0 / 2% | 71.6 / 3% | 74.8 / 1% | 24.2 / 41% |

Paired difference to the submitted controller (same scenario and seed), mean +- standard error:
- no robust tightening: -0.72 +- 0.40 (2000 episodes)
- fixed 0.2 m margin instead of WDRO: -0.71 +- 0.45 (2000 episodes)
- SCP instead of GCS: -0.04 +- 0.39 (2000 episodes)
- no lateral-speed cap: -5.48 +- 0.82 (2000 episodes)
- no robustness fixes: -2.32 +- 0.52 (2000 episodes)
- no hazard avoidance: -52.92 +- 1.57 (2000 episodes)

## GCS + WDRO cascade (submitted), outcome breakdown, training seeds

| Scenario | score | success | off_pad | hazard | crash | hard | out | timeout | fuel (successes) | ms/step (mean / worst episode) |
|---|---|---|---|---|---|---|---|---|---|---|
| S01 | 85.6 | 99% | 1% | 0% | 0% | 0% | 0% | 0% | 2.72 s | 3.30 / 7.90 |
| S02 | 77.2 | 97% | 0% | 2% | 1% | 0% | 0% | 0% | 3.71 s | 2.51 / 14.04 |
| S03 | 77.7 | 96% | 0% | 4% | 0% | 0% | 0% | 0% | 3.13 s | 2.70 / 5.39 |
| S04 | 79.4 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 4.03 s | 2.85 / 20.05 |
| S05 | 59.4 | 89% | 0% | 11% | 0% | 0% | 0% | 0% | 4.93 s | 4.22 / 8.32 |
| S06 | 81.6 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.68 s | 2.95 / 4.85 |
| S07 | 79.9 | 97% | 0% | 0% | 0% | 0% | 0% | 2% | 3.28 s | 4.31 / 9.20 |
| S08 | 77.4 | 96% | 0% | 0% | 4% | 0% | 0% | 0% | 3.68 s | 2.44 / 5.36 |
| S09 | 79.8 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.95 s | 2.87 / 23.96 |
| S10 | 72.7 | 98% | 0% | 0% | 0% | 0% | 2% | 0% | 4.99 s | 4.08 / 21.05 |
| **all** | **77.1** | 97% | 0% | 2% | 0% | 0% | 0% | 0% | 3.80 s | 3.22 / 23.96 |

## Mean score per scenario, public leaderboard seeds 1000-1009 (10 per scenario)

| Scenario | GCS + WDRO cascade (submitted) | GCS + WDRO, before the robustness fixes | SCP cascade (first version) | Tuned cascade (hazard-blind) | Q4 cascade | Heuristic | PPO |
|---|---|---|---|---|---|---|---|
| S01 Tranquility Base | 86.3 | 79.4 | 86.6 | 89.4 | 88.4 | 49.9 | 66.8 |
| S02 Crosswind Mesa | 81.9 | 76.5 | 79.7 | 71.8 | -62.0 | -77.6 | -50.0 |
| S03 Gusty Crater | 83.1 | 78.7 | 84.1 | 59.4 | 14.0 | -61.3 | -10.8 |
| S04 Spire Pass | 68.8 | 76.2 | 47.5 | -13.5 | -15.0 | -55.9 | -56.8 |
| S05 Canyon | 77.9 | 75.3 | 74.7 | -27.5 | -44.7 | -52.0 | -53.7 |
| S06 Plume | 80.2 | 76.6 | 81.2 | -53.9 | -53.9 | -51.1 | -51.7 |
| S07 Phobos Drift | 85.0 | 84.8 | 82.4 | 36.2 | 43.1 | -56.4 | -38.5 |
| S08 Heavy Ledge | 81.7 | 78.9 | 58.0 | 73.3 | -1.1 | 27.7 | -29.7 |
| S09 Boulder Field | 79.3 | 77.9 | 68.2 | 87.3 | 67.7 | -29.1 | -20.6 |
| S10 Storm Gauntlet | 78.3 | 63.1 | 68.8 | -58.5 | -52.1 | -54.3 | -54.3 |
| **overall** | **80.3** | **76.7** | **73.1** | **26.4** | **-1.6** | **-36.0** | **-29.9** |

## Ablation, public leaderboard seeds 1000-1009 (10 per scenario): mean score / hazard-collision rate

| Scenario | submitted | no hazard avoidance |
|---|---|---|
| S01 | 86.3 / 0% | 89.4 / 0% |
| S02 | 81.9 / 0% | 71.8 / 10% |
| S03 | 83.1 / 0% | 59.4 / 20% |
| S04 | 68.8 / 0% | -13.5 / 70% |
| S05 | 77.9 / 0% | -27.5 / 80% |
| S06 | 80.2 / 0% | -53.9 / 100% |
| S07 | 85.0 / 0% | 36.2 / 0% |
| S08 | 81.7 / 0% | 73.3 / 10% |
| S09 | 79.3 / 0% | 87.3 / 0% |
| S10 | 78.3 / 0% | -58.5 / 100% |
| **all** | 80.3 / 0% | 26.4 / 39% |

Paired difference to the submitted controller (same scenario and seed), mean +- standard error:
- no hazard avoidance: -53.85 +- 7.10 (100 episodes)

## GCS + WDRO cascade (submitted), outcome breakdown, public leaderboard seeds 1000-1009

| Scenario | score | success | off_pad | hazard | crash | hard | out | timeout | fuel (successes) | ms/step (mean / worst episode) |
|---|---|---|---|---|---|---|---|---|---|---|
| S01 | 86.3 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 2.74 s | 3.09 / 4.96 |
| S02 | 81.9 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.61 s | 2.16 / 3.06 |
| S03 | 83.1 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.39 s | 2.59 / 3.63 |
| S04 | 68.8 | 90% | 0% | 0% | 0% | 10% | 0% | 0% | 4.16 s | 2.84 / 6.48 |
| S05 | 77.9 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 4.43 s | 3.23 / 4.98 |
| S06 | 80.2 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.95 s | 2.90 / 3.68 |
| S07 | 85.0 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.01 s | 3.51 / 8.39 |
| S08 | 81.7 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 3.67 s | 2.56 / 3.89 |
| S09 | 79.3 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 4.13 s | 2.29 / 5.44 |
| S10 | 78.3 | 100% | 0% | 0% | 0% | 0% | 0% | 0% | 4.34 s | 2.69 / 5.69 |
| **all** | **80.3** | 99% | 0% | 0% | 0% | 1% | 0% | 0% | 3.74 s | 2.78 / 8.39 |

