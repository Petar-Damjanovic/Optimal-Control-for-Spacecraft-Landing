### Success rate (100 seeds per condition)

| Condition | LCvx cascade | Heuristic | PPO |
|---|---|---|---|
| nominal | 100% | 96% | 93% |
| heavy | 100% | 48% | 82% |
| light | 99% | 96% | 100% |
| gusty | 97% | 86% | 49% |
| storm | 98% | 65% | 24% |
| **all 500** | **98.8%** | **78.2%** | **69.6%** |

### Fuel per successful landing (seconds of full thrust; x 80 = grams)

| Condition | LCvx cascade | Heuristic | PPO |
|---|---|---|---|
| nominal | 2.41 s (192 g) | 1.77 s (141 g) | 3.33 s (266 g) |
| heavy | 2.62 s (210 g) | 1.76 s (141 g) | 2.87 s (230 g) |
| light | 2.32 s (185 g) | 1.34 s (107 g) | 3.97 s (318 g) |
| gusty | 2.42 s (194 g) | 1.86 s (149 g) | 3.35 s (268 g) |
| storm | 2.70 s (216 g) | 2.44 s (195 g) | 3.33 s (266 g) |
| **all** | **2.49 s (199 g)** | **1.79 s (144 g)** | **3.41 s (272 g)** |

### Computation time, touchdown speed, flight time, score (all 500 episodes)

| Metric | LCvx cascade | Heuristic | PPO |
|---|---|---|---|
| Policy time per control step (mean) | 0.85 ms | 0.01 ms | 0.36 ms |
| ... nominal | 0.77 ms | 0.01 ms | 0.36 ms |
| ... heavy | 1.00 ms | 0.01 ms | 0.34 ms |
| ... light | 0.96 ms | 0.01 ms | 0.38 ms |
| ... gusty | 0.82 ms | 0.01 ms | 0.36 ms |
| ... storm | 0.72 ms | 0.01 ms | 0.33 ms |
| Touchdown speed, successes (mean abs vy) | 1.15 m/s | 0.61 m/s | 0.24 m/s |
| Flight time, successes (mean) | 5.5 s | 4.2 s | 7.7 s |
| Leaderboard-style score (mean) | 86.5 | 71.5 | 58.5 |

### Outcomes over all 500 episodes

| Outcome | LCvx cascade | Heuristic | PPO |
|---|---|---|---|
| success | 494 | 391 | 348 |
| off_pad | 5 | 72 | 141 |
| crash | 0 | 26 | 1 |
| hard | 0 | 10 | 0 |
| out | 0 | 1 | 0 |
| timeout | 1 | 0 | 10 |

### Failures per condition (outcome: count)

| Condition | LCvx cascade | Heuristic | PPO |
|---|---|---|---|
| nominal | none | off_pad 4 | off_pad 5, timeout 2 |
| heavy | none | off_pad 19, crash 23, hard 10 | off_pad 16, timeout 2 |
| light | timeout 1 | off_pad 4 | none |
| gusty | off_pad 3 | off_pad 14 | off_pad 49, timeout 2 |
| storm | off_pad 2 | off_pad 31, crash 3, out 1 | off_pad 71, crash 1, timeout 4 |
