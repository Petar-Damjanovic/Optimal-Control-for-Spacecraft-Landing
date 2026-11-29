# Question 5, versions 5 and 6: new methods for the two problems (2026-11-25)

v5 (sections 1-7): stochastic tube MPC for the final descent. v6 (section 8): v5 plus a barrier on the map top. v7 (section 10): v6 plus fuel settings for S05 and S09. v8 (section 12): v7 plus slower replanning in S06. v8 is the submitted default.

## 1. What the literature offers

**Nonconvex hazard avoidance** (the box must stay outside a union of convex polygons):

| Method | Idea | Trade-off |
|---|---|---|
| SCP / Convex Feasible Set (Liu et al. 2018, `docs/1709.00627`) | linearize each obstacle into a separating half-plane around a reference, iterate | local: the side of each hazard comes from the reference (our v1) |
| Graph of Convex Sets (Marcucci et al. 2023, `docs/2205.04422`) | cover free space with convex regions, shortest path through the graph | global route choice, tight relaxation (our v2-v4) |
| Fast path planning through safe boxes (Marcucci, Nobel, Tedrake, Boyd, T-RO 2024) | GCS-like corridors with offline preprocessing, very fast online | scales to thousands of boxes; same convex-corridor principle |
| MICP (Schouwenaars et al. 2001; Richards & How 2002) | binary per obstacle face and node | exact and global, but NP-hard; corridor methods are reported 50-200x faster |
| OBCA (Zhang, Liniger, Borrelli, TCST 2021) | exact smooth reformulation of polytope-polytope avoidance by duality | NLP, gives signed distance / least-intrusive trajectories |
| State-triggered constraints (Szmuk, Reynolds, Acikmese 2018/2019) | logic ("if near the feature then avoid") inside successive convexification | built for powered descent, continuous formulation |
| Time-triggered corridors (quadrotors, 2022) | each node is assigned a convex corridor by time | convex QP per solve |

**Robustness and disturbance rejection:**

| Method | Idea |
|---|---|
| Tube MPC (Mayne et al. 2005) | nominal plan + feedback; constraints tightened by a robust invariant error tube |
| Probabilistic reachable sets / stochastic MPC (Hewing & Zeilinger 2018; constraint-tightening SMPC) | propagate the error covariance under the feedback, tighten each constraint by a quantile: chance constraints with recursive feasibility |
| Scenario MPC (Calafiore & Campi 2006); particle MPC with OU wind | optimize over sampled disturbance paths |
| WDRO (Mohajerin Esfahani & Kuhn 2018) | worst case over a Wasserstein ball of measured errors (our v2-v4 margins) |
| INDI (Smeur, de Croon, Chu 2018; INDI/H-infinity 2025) | incremental acceleration feedback: cancel the measured disturbance every step |

## 2. What our data says about where to act

* The plans are not the problem: replaying all 60 validation failures of v3, **0 hazard hits happened while following a plan**. Every hazard hit and crash happened in the final descent below the gate (a fixed descent law, not an optimizer), and the "out" failures happen during the approach when the tilt limit saturates in strong shear wind (S10 climbs out of the top of the map).
* Disturbance prediction is not the bottleneck by itself: with the simulator's **true** gust at every step, the score changes by only +0.20 +- 0.49 (`q5_wind_oracle.md`); a Kalman filter that cut the estimation error by 10-39 % gave -0.1 +- 0.9. What matters is how the prediction is USED near the hazards.

So the new method goes where the failures are: the final descent, with a fast optimization-based feedback loop that knows the hazards, the gust forecast and its uncertainty.

## 3. New method: stochastic tube MPC for the final descent (`submissions/landing_mpc.py`)

Every control step (50 Hz) a convex QP (OSQP, about 2-3 ms) plans the lateral motion over the rest of the descent:

1. **Exact convexification of the hazards** (time-triggered corridor idea). The vertical motion follows the braking law, so the height y_k of every node is predicted before the solve. At a known height, "the lander's box misses every convex polygon" is ONE interval constraint per node: the slab of the box meets each polygon in an x-range, and the free interval containing the pad centre is x_lo(y_k) <= x_k <= x_hi(y_k). No relaxation and no binaries (the MICP choice of side is fixed by the pad: the lander lands between its neighbours); map edges are intervals too.
2. **Disturbance prediction.** Known wind (mean + shear at the predicted height of each node) plus the OU gust forecast xi_hat exp(-t / tau) in the dynamics.
3. **Probabilistic reachable sets.** The error between the plan and the real lander is driven by what the forecast cannot know: the OU innovation, the error of the current estimate (measured: 0.3-0.7 m/s^2 RMS) and the engine's random dispersion. Its covariance under the closed loop (PD approximation with the attitude lag) is propagated exactly (Van Loan discretization); each interval is tightened by kappa sigma_x(t_k), kappa = Phi^-1(0.95). Tube half-widths at 1 s: 0.15 m (calm S01) to 0.34 m (S03, gust std 1.2).
4. **Attitude lag** as a third state (the thrust must rotate before it pushes sideways), and |u| <= tan(30 deg) x vertical thrust.
5. Soft (exact-penalty) interval constraints keep the QP always feasible.

## 4. Screening on held-out seeds 200-279 (paired, the 560 episodes it affects)

| Variant | Difference vs submitted | Failures |
|---|---|---|
| descent MPC (kappa 1.645) | **+0.92 +- 0.53** | 8 -> 4 (S03 3 -> 0, S10 hazard fixed) |
| softer state weights | +0.92 +- 0.53 | 8 -> 4 |
| kappa 2.33 (99 %) | identical | 8 -> 4 |
| gentle inputs (r_u 0.3) | -0.07 +- 0.14 | 8 -> 9 (S03 failures back) |
| + vertical thrust cap (no climb) | worse: S10 outs 3 -> 1 but S02 +2 hazards | 8 -> 5 |

The MPC costs about 0.03 s of fuel per landing (it acts more), and gains in the gusty scenarios (S03 +5.3, S10 +1.8).

## 5. Per-scenario settings confirmed on unseen seeds

From the public-seed screen, only settings that also won on BOTH unseen sets (seeds 0-199 and 200-279) were kept (`SCENARIO_TUNED`): S01 coasting (+1.1 / +1.18 +- 0.20), S04 time margin 1.2 and replans every 0.8 s (+2.4 / +2.03 +- 0.44), S07 (+0.4 / +0.86 +- 0.36) and S08 (+0.5 / +0.72 +- 0.14) settings of the good-format controller. S09 coasting did not hold (-1.22 +- 2.42) and was dropped.

## 6. Final validation (seeds 0-199)

The MPC was chosen on seeds 200-279 only, so its effect here is an independent test. The four per-scenario settings also used seeds 0-199 as one of their two confirmation sets.

| | v4 (submitted so far) | **v5** | change (paired) |
|---|---|---|---|
| Seeds 0-199 (2000 episodes) | 79.87, 24 failures | **81.08, 11 failures** | **+1.22 +- 0.28** |
| Public seeds (100 episodes) | 80.17 | **81.89, 0 failures** | |

| Scenario | v4 | v5 | change | failures |
|---|---|---|---|---|
| S01 | 85.6 | 87.2 | +1.6 +- 0.8 | 2 -> 1 |
| S02 | 77.2 | 80.1 | +2.9 +- 1.5 | 6 -> 2 |
| S03 | 77.7 | 83.5 | +5.8 +- 2.1 | 9 -> 1 |
| S04 | 79.4 | 81.5 | +2.1 +- 0.5 | 1 -> 0 |
| S05 | 73.5 | 73.5 | 0 | 0 -> 0 |
| S06 | 81.6 | 81.0 | -0.7 +- 0.5 | 0 -> 1 |
| S07 | 87.4 | 87.8 | +0.4 +- 0.2 | 0 -> 0 |
| S08 | 83.7 | 84.3 | +0.5 +- 0.1 | 0 -> 0 |
| S09 | 79.8 | 79.6 | -0.2 | 1 -> 1 |
| S10 | 72.7 | 72.5 | -0.2 | 5 -> 5 |

Using the MPC only where the gust std is at least 0.8 (S03, S10) would give +1.00 +- 0.24 with 15 failures: the MPC also saves S02's boulder hits, so it stays on everywhere.

`dist/submission.zip` was rebuilt with `landing_mpc.py` and gives 81.89 on the public seeds from a clean folder (100 % landed, 4.3 ms per step). `dist/submission_public.zip` (public-overfit, 84.06 public, 77.92 on seeds 0-199) is unchanged.

## 7. What was left after v5

* S10's 5 failures are climbs out of the top of the map during the approach: in the storm the shear wind grows with height, the tilt saturates at 35 deg, and full thrust pushes the lander up into stronger wind. Addressed in v6 (section 8).
* Fuel: the MPC costs about 0.03 s per landing; v5 uses 3.6-3.7 s per landing on average versus the leader's 3.37 s on the public seeds.

## 8. v6: a barrier on the map top (2026-11-25, evening)

**Diagnosis.** Every climb-out starts the same way. The lander rides the shear tailwind near the plan's ceiling, which is 2 m below the map top. Then a gust, or a replan from the perturbed state, reverses the lateral demand while it moves at 4-6 m/s. The attitude needs 0.6-0.8 s to swing by about 50 deg. Meanwhile the tracker flies the thrust |a_cmd| (up to full) along an axis that is still almost vertical, so the lander climbs at 2-4 m/s. Where the engine can hover, its 50 % minimum thrust nearly cancels gravity, so the vertical braking with the engine on is only |g| - rho1/m = 0.3-1.8 m/s^2. A 3 m/s climb then needs 2.5-15 m to stop, and the lander leaves through the top.

**Three remedies, screened on seeds 200-279** (the 7 scenarios this controller flies, 560 episodes, paired against v5; v5 has 4 failures there, 3 of them S10 climb-outs):

| remedy | idea | difference | S10 failures |
|---|---|---|---|
| lower plan ceiling (`ceil_plan` 3 / 4 / 5 m below the top) | tightened state constraint in the SOCP | -0.40 +- 0.31 / 71.9 / 52.8 (score) | 3 -> 1 at 3 m, but 0.46 s more fuel per S10 landing (less tailwind); the 4-5 m ceilings put the starts of S02, S04, S06 within 1 m of the ceiling (27 / 92 crashes) |
| vertical-priority allocation (`alloc="vprio"`, as in PX4's position controller) | when the commanded direction is beyond the tilt limit, keep its vertical component and let the lateral one saturate | -0.38 +- 0.49 | 3 -> 4 (the lander now leaves through the side instead) |
| **barrier on the map top with an engine-off backup** (`ceil_guard`) | see below | **+0.66 +- 0.27** (3 m) | **3 -> 0** |

**The barrier.** h(y, v_y) = y_top - delta - y - v_y^2 / (2 b), with b = |g| - (rho1/m) cos(theta). This is the room left at the top of the climb if the engine stays at its minimum. When h < 0, the engine-on braking cannot stop the climb delta metres below the top, so the main engine is cut. Free fall brakes at |g| = 10 m/s^2, 5-30 times more, and the engine relights as soon as h >= 0 again.

This is a safety filter with a backup policy, the idea behind backup control barrier functions (Gurriet et al., IEEE Access 2020; Chen, Jankovic, Santillo & Ames, CDC 2021): an invariant set is defined by a simple backup action and enforced only when the nominal input would leave it. Here the backup is trivially safe. It acts only on climbs near the top, which in these maps is at least 4 m above every obstacle, and only for a few tenths of a second at a time. It also saves fuel, because the arcs it cuts are flown engine-off.

Screened margins delta = 1 / 2 / 2.5 / 3 / 4 m: +0.14 / +0.42 / +0.35 / +0.66 / +0.57. delta = 3 m (1 m below the plan's own ceiling) was adopted. A larger delta intervenes earlier in the climb, while the lander is still close to its plan.

**Validation (seeds 0-199, 2000 episodes, independent of the choice):** 81.08 -> **81.52** (+0.43 +- 0.16 paired), failures 11 -> 6.

| scenario | v5 | v6 | change | failures |
|---|---|---|---|---|
| S02 | 80.1 | 81.2 | +1.2 +- 0.8 | 2 -> 0 |
| S09 | 79.6 | 80.2 | +0.6 +- 0.4 | 1 -> 0 |
| S10 | 72.5 | 75.1 | +2.6 +- 1.4 | 5 -> 3 (0.33 s less fuel per landing) |
| others | | | 0.0 | unchanged |

Public seeds: 81.89 -> 81.84 (-0.06 +- 0.10, all 100 landed; S10 burns 0.19 s more there, S09 0.07 s less).

The 3 S10 failures left are side exits through the right map edge, 3.25 m from the pad centre. Two of them (seeds 21 and 151) involve the barrier itself: the plan flies legitimately at about 9.1 m, just below the cut line at 9.23 m. A small upward drift then triggers a cut while the lander is pushing at full tilt against a 3-4 m/s^2 gust. The margin was not re-tuned on these validation seeds.

The public-tuned version keeps the barrier off (with it: public 84.06 -> 82.07, new failures in S09 and S10).

`dist/submission.zip` was rebuilt (v6) and gives 81.84 on the public seeds from a clean folder (100 % landed, 3.9 ms per step). `dist/submission_public.zip` was rebuilt and still gives 84.06.

## 9. What was left after v6

* S10's side exits (3 in 200): the replan after a gust can ask for a thrust reversal the attitude cannot follow for 0.6-0.8 s. A plan whose first thrust is constrained near the current one was tested in v7 (section 10) and rejected.
* Fuel: about 0.3 s per landing separated us from the leader on the public seeds. Each 0.1 s is worth 0.5 points (score = 100 - 5 x fuel for a landing).

## 10. v7: fuel in S05, S09 and S10 (2026-11-26)

**Where the fuel goes.** Where the engine can hover, it runs at 50 % or more whenever it is on, so fuel is about 0.5 x engine-on time plus the thrust above that floor. The floor dominates. Measured on 24 held-out episodes per scenario, all landed:

| scenario | fuel per landing | flight | largest phase |
|---|---|---|---|
| S05 | 5.46 s | 10.1 s | the good-format controller's align phase: 5.7 s, 3.33 s of fuel, spent hovering above the canyon until it is centred between its padded walls |
| S09 | 3.96 s | 7.3 s | the approach: 5.2 s, 3.06 s of fuel |
| S10 | 4.71 s | 8.6 s | the approach: 6.4 s, 3.82 s of fuel |

**Protocol.** Screen on seeds 200-279, confirm on the fresh seeds 400-599 (never used before), then validate on seeds 0-199. A single failure in 80 episodes is too little to choose on: our own controller in S05 had 1 hazard hit in 80 on seeds 200-279, but 11 failures in 200 on seeds 400-599.

**Screens**, paired. S09 and S10 are compared with v6; S05 with the good-format controller as submitted.

| scenario | variant | 200-279 | 400-599 | decision |
|---|---|---|---|---|
| S05 | good-format controller with attitude_delay 0 instead of 0.15 s (padding about 0.12 -> 0.04 m) | +1.52 +- 0.21 | +1.45 +- 0.13 | **adopted** (0 failures in 280) |
| S05 | attitude_delay 0.1 / 0.05 s | +0.63 / +1.2 | +0.64 / +1.18 | |
| S05 | our controller (v6, with the descent MPC) | +0.88 +- 1.81 (1 hazard) | 68.4 vs 73.5 (11 failures) | rejected |
| S05 | ours, with no final descent while \|v_x\| > 0.8 m/s | +2.16 +- 0.54 | +0.98 +- 0.72 (1 crash) | not adopted: riskier, same mean |
| S09 | coasting arcs (`coast`) | +3.29 +- 0.31 | +5.21 +- 0.64 | **adopted** (0 failures) |
| S09 | coasting only high above the hazards / time margin 1.0 | +2.22 / +1.80 | +4.43 / +3.40 | |
| S10 | time margin 1.0 (the fuel-optimal flight time) | +1.00 +- 0.40 | +0.03 +- 0.69 (2 outs) | did not hold |
| S10 | replans every 0.8 s / 0.3 s, margin 1.05, shorter or looser lateral-speed cap | +0.9 ... -3.0 | -0.4 ... -1.4 | none held |
| S10 | coasting, coasting only high up, faster gate, faster touchdown | -6.0 ... -0.9 | | rejected |
| S10 | plan thrust smoothing: first thrust within 12 deg of the body axis, as in the good-format controller (`thrust_smooth`) | -9.8 +- 3.2 | -10.7 +- 2.2 | rejected (5 / 14 failures) |

Coasting now holds in S09, which it did not before v6. Its failures were the climb that leaves the map, which the v6 barrier now stops, and the final descent, which the tube MPC now flies.

S10 is dominated by rare, chaotic failures. Every setting that saves fuel there also adds failures on one of the two seed sets.

**Validation (seeds 0-199, 2000 episodes):** 81.52 -> **82.07** (+0.55 +- 0.04 paired), failures 6 -> 6.

| scenario | v6 | v7 | change | fuel per landing |
|---|---|---|---|---|
| S05 | 73.5 | 75.1 | +1.6 +- 0.1 | 5.30 -> 4.98 s |
| S09 | 80.2 | 84.1 | +3.9 +- 0.3 | 3.97 -> 3.18 s |

**Public seeds:** 81.84 -> **82.55**, all 100 landed (S05 71.9 -> 74.0, S09 79.5 -> 84.5). The average fuel per landing is 3.49 s, against the leader's 3.37 s at the time we checked. `dist/submission.zip` was rebuilt and tested from a clean folder: 82.55, 4.5 ms per step. `dist/submission_public.zip` was rebuilt and still gives 84.06.

## 11. What is left

* S10 (75.1 on seeds 0-199, 3 failures in 200): no fuel setting held on both seed sets, and the thrust-smoothed plans react too slowly to the gusts for our tracker.
* S05 (75.1): our own controller with the 0.8 m/s rule lands with only 0.03-0.13 s less fuel than the adopted good-format setting, and it crashed once in 280 episodes, so the remaining S05 gain is small.

## 12. v8: what the never-used seeds 600-999 say, and the replanning rate (2026-11-26)

Seeds 600-799 and 800-999 had never been used. We screened on 600-799 and confirmed on 800-999, with 1,400 episodes per set in the seven scenarios our controller flies; seeds 0-199 were the final check. Script: `scripts/tune_q5.py`, rows in `results/tune_q5_rows/*_600-799.json` and `*_800-999.json`.

**Version 7 on the new seeds** (our seven scenarios): 81.80 +- 0.26 on 600-799 and 81.61 on 800-999, against 81.93 on 0-199. The validation estimate holds; the expected score over all ten scenarios is about 81.9-82.0.

A bootstrap of the private leaderboard (30 seeds per scenario) gives a 90 % interval of 81.2-82.6. The same bootstrap for the 10 public seeds per scenario gives 80.5-82.8, so the public score of 82.55 was on the lucky side.

**Where the remaining failures are.** There were 18 failures in 2,800 new episodes (0.64 %):

| failure | count | note |
|---|---|---|
| hard landing | 7 | touchdown at 2.1-2.4 m/s |
| crash at touchdown | 5 | touchdown at 1.75-2.4 m/s |
| hazard contact | 5 | |
| out of the map | 1 | |

By scenario, the coasting scenarios lead: S09 has 7 and S01 has 3, then S10 4, S02 2, S03 1 and S06 1. Touchdown speed averages 1.0 m/s as designed, but 2-6 % of landings touch down above 1.6 m/s.

**Screens** (paired against v7 on the same seeds):

| variant | 600-799 | 800-999 | 0-199 | decision |
|---|---|---|---|---|
| replan every 0.3 s | -0.13 +- 0.25 | | | rejected: hazards down, hard landings up |
| replan every 0.8 s, all scenarios | -0.01 +- 0.34 | -0.72 +- 0.41 | | rejected (S01 -3 on both sets) |
| replan on 0.3 m drift | -0.17 +- 0.24 | | | rejected |
| replan on 0.5 m drift (`replan_drift`) | +0.11 +- 0.11 | +0.23 +- 0.15 | -0.05 +- 0.09 | not adopted: no reliable effect (off in the code) |
| replan when the gust estimate leaves the forecast by 1 m/s^2 | -0.06 +- 0.08 | | | rejected |
| touchdown target 0.8 / 0.9 m/s | -0.46 / -0.14 | | | rejected: more fuel, the hard landings stay |
| **S06: replan every 0.8 s** | +0.99 +- 0.52 (S06) | +0.71 +- 0.10 (S06) | **+1.2 +- 0.5 (S06, failures 1 -> 0)** | **adopted** (public S06 +1.3) |

The replanning rate barely matters on average. The 50 Hz loop does the correcting, and the per-scenario swings come from a few chaotic failures moving between seeds.

In S06, replanning less often saves 0.15-0.25 s of fuel per landing, as in S04. The hard touchdowns come from disturbances in the last moments, not from the target speed.

**v8** = v7 + `SCENARIO_TUNED["S06"] = dict(replan_every=40)`. On seeds 0-199 it scores 82.07 -> **82.19** (+0.12 +- 0.05), with failures 6 -> 5. `dist/submission.zip` was rebuilt and gives **82.68** on the public seeds from a clean folder (all 100 landed, 5.0 ms per step). `dist/submission_public.zip` still gives 84.06.
