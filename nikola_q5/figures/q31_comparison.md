Case A, N = 20, t_f fixed at 2.9054 s (SOCP optimum of Question 3.1)
SOCP: fuel 155.671 g, status optimal, certified True (max relative gap 8.7e-07); build 4.6 ms, first solve 28.2 ms, later solves median 8.6 ms
SLSQP: 12 random initial guesses (seed 0), this takes several minutes ...

| Method | Fuel (g) | Converged | Feasible | Time per solve |
|---|---|---|---|---|
| SOCP (Clarabel), first solve | 155.67 | 1/1 | 1/1 | 28.2 ms (incl. compilation) |
| SOCP (Clarabel), later solves | 155.67 | 20/20 | 20/20 | 8.6 ms (median of 20) |
| SLSQP, 12 random starts (min / median / max) | 156.19 / 156.85 / 158.32 | 11/12 | 12/12 | 5.2 / 10.1 / 18.7 s |

SLSQP total wall-clock time 130 s; median SLSQP / median later SOCP solve = 1169x
best feasible SLSQP fuel minus SOCP fuel: +0.524 g

| Start | Converged | Feasible | Fuel (g) | Time (s) |
|---|---|---|---|---|
| 0 | yes | yes | 156.19 | 11.4 |
| 1 | yes | yes | 156.78 | 9.4 |
| 2 | yes | yes | 158.32 | 7.7 |
| 3 | yes | yes | 157.00 | 8.3 |
| 4 | yes | yes | 156.91 | 5.7 |
| 5 | yes | yes | 156.42 | 18.7 |
| 6 | yes | yes | 156.96 | 14.5 |
| 7 | yes | yes | 156.69 | 6.5 |
| 8 | yes | yes | 156.26 | 15.2 |
| 9 | no | yes | 157.27 | 16.7 |
| 10 | yes | yes | 157.59 | 5.2 |
| 11 | yes | yes | 156.75 | 10.7 |
