## Question 3.2: Case B (r0 = (-6, 9) m, v0 = (-6, 0) m/s, 0.17 kg of fuel)

| Quantity | Value |
|---|---|
| Search interval from `tgo_bounds` | [0.50, 4.25] s |
| Minimum-fuel guidance to the pad center | no feasible t_f: 0/25 search solves feasible with certify=True, 0/25 with certify=False, 0/121 on an extra sweep |
| Stage 1: minimum landing error d* | **2.4961 m** |
| Corresponding time of flight t_f | **3.649 s** |
| Stage 2: touchdown | x_N = -2.4971 m (d* + 1.0 mm), y_N = -4.8e-16 m, v_N = (-3.3e-15, 1.0e-14) m/s |
| Fuel consumed (plan) | **169.99 g** of 170 g (the whole tank) |
| Stage 2 certificate | max relative gap 5.5e-08 (certified) |
| Simulated ('accel') | lands at x = -2.4971 m, y = -3.5e-13 m, speed 1.4e-13 m/s, fuel 169.99 g, thrust violation 0.034 N, glide violation 2.25 mm |
| Guidance time (stage 1 search + stage 2) | 0.32 s |
| Same with certify=False | d* = 2.4850 m at t_f = 3.623 s, but the stage-2 plan has max relative gap 3.6e-02 (not certified) |

## Question 3.3: Benchmark B1 with certify=False

| Case | Guidance | t_f (s) | Max rel. gap | Lossy intervals | Min ||T_k|| (N) | Thrust viol. (N) | Landed (run_b1) | Real engine: height at t_f (cm) | Real engine: speed (cm/s) |
|---|---|---|---|---|---|---|---|---|---|
| 0 | min-fuel | 2.363 | 4.1e-06 | 0 | 43.50 | 0.019 | yes | 0.3 | 0.2 |
| 1 | min-fuel | 2.196 | 9.1e-02 | 1 | 39.56 | 3.956 | yes | 6.2 | 4.6 |
| 2 | min-fuel | 2.304 | 7.8e-02 | 1 | 40.09 | 3.422 | yes | 5.9 | 4.1 |
| 3 | min-fuel | 2.887 | 7.3e-02 | 1 | 40.30 | 3.219 | yes | 10.4 | 5.0 |
| 4 | min-fuel | 2.574 | 1.3e-01 | 1 | 37.67 | 5.841 | yes | 13.0 | 7.6 |
| 5 | min-fuel | 2.979 | 1.3e-01 | 24 | 37.71 | 5.805 | yes | 18.2 | 9.5 |
| 6 | min-fuel | 3.018 | 9.4e-03 | 3 | 43.09 | 0.433 | yes | 1.8 | 0.9 |
| 7 | min-fuel | 2.779 | 1.0e-01 | 9 | 39.09 | 4.423 | yes | 14.6 | 6.1 |
| 8 | min-fuel | 2.378 | 1.3e-01 | 1 | 37.76 | 5.758 | yes | 12.4 | 6.9 |
| 9 | min-fuel | 2.389 | 1.3e-01 | 1 | 37.96 | 5.554 | yes | 10.2 | 6.7 |
| 10 | min-fuel | 3.138 | 1.2e-01 | 1 | 38.26 | 5.263 | yes | 16.1 | 8.5 |
| 11 | min-fuel | 2.717 | 1.3e-01 | 1 | 37.68 | 5.833 | yes | 15.6 | 8.0 |
| 12 | min-fuel | 2.640 | 1.3e-01 | 1 | 37.99 | 5.522 | yes | 13.2 | 7.3 |
| 13 | min-fuel | 2.852 | 1.3e-01 | 23 | 37.80 | 5.716 | yes | 323.9 | 156.3 |
| 14 | min-fuel | 2.561 | 2.7e-06 | 0 | 43.50 | 0.022 | yes | 0.3 | 0.2 |
| 15 | min-fuel | 2.548 | 1.2e-01 | 1 | 38.20 | 5.317 | yes | 12.7 | 6.6 |
| 16 | min-fuel | 2.359 | 1.3e-01 | 1 | 37.79 | 5.721 | yes | 10.8 | 6.7 |
| 17 | two-stage | 3.752 | 6.3e-02 | 1 | 40.75 | 2.780 | yes | 8.8 | 6.5 |
| 18 | two-stage | 3.106 | 3.0e-07 | 0 | 43.50 | 0.029 | yes | 1.2 | 0.7 |
| 19 | two-stage | 3.314 | 1.2e-01 | 1 | 38.45 | 5.075 | yes | 11.5 | 9.9 |

Lossy plans (relative gap > 1e-4): 17/20, cases [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 15, 16, 17, 19]; max relative gap 0.134; lossy intervals per lossy plan: 1-24; smallest planned thrust 37.67 N (rho1 = 43.5 N, rho1 cos(theta_max) = 37.67 N)
Provided simulator: 20/20 flagged landed, max thrust violation 5.84 N
Real engine (||T|| clipped to [rho1, rho2]): 4/20 land; lossy plans end 1.8-323.9 cm above the touchdown point

## Question 3.3: Benchmark B1 with certify=True (summary table)

| Case | Guidance | t_f (s) | Landed | Miss d_land (m) | d* (m) | Fuel (g) | Thrust viol. V_T (N) | Glide viol. V_gs (mm) | Max rel. gap | Guidance time (s) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | min-fuel | 2.363 | yes | 0.000 | - | 131.78 | 0.019 | 0.00 | 4.1e-06 | 0.279 |
| 1 | min-fuel | 2.267 | yes | 0.000 | - | 115.44 | 0.023 | 0.00 | 7.2e-05 | 0.233 |
| 2 | min-fuel | 2.365 | yes | 0.000 | - | 123.89 | 0.023 | 0.00 | 8.7e-05 | 0.243 |
| 3 | min-fuel | 3.329 | yes | 0.000 | - | 158.30 | 0.032 | 0.00 | 8.7e-05 | 0.232 |
| 4 | min-fuel | 2.827 | yes | 0.000 | - | 137.25 | 0.026 | 0.00 | 7.2e-05 | 0.290 |
| 5 | min-fuel | 3.516 | yes | 0.000 | - | 159.36 | 0.031 | 0.00 | 7.8e-05 | 0.237 |
| 6 | min-fuel | 3.484 | yes | 0.000 | - | 165.37 | 0.031 | 0.00 | 6.1e-05 | 0.260 |
| 7 | min-fuel | 3.019 | yes | 0.000 | - | 154.50 | 0.026 | 0.00 | 3.8e-05 | 0.224 |
| 8 | min-fuel | 2.666 | yes | 0.000 | - | 131.64 | 0.025 | 0.00 | 6.3e-05 | 0.236 |
| 9 | min-fuel | 2.485 | yes | 0.000 | - | 127.25 | 0.024 | 0.00 | 8.1e-05 | 0.249 |
| 10 | min-fuel | 3.349 | yes | 0.000 | - | 163.45 | 0.028 | 0.00 | 6.6e-05 | 0.245 |
| 11 | min-fuel | 2.928 | yes | 0.000 | - | 146.45 | 0.028 | 0.00 | 9.1e-05 | 0.274 |
| 12 | min-fuel | 2.709 | yes | 0.000 | - | 145.16 | 0.023 | 0.00 | 3.1e-05 | 0.306 |
| 13 | min-fuel | 3.298 | yes | 0.000 | - | 155.61 | 0.030 | 0.00 | 4.6e-05 | 0.295 |
| 14 | min-fuel | 2.561 | yes | 0.000 | - | 137.29 | 0.022 | 0.00 | 2.7e-06 | 0.308 |
| 15 | min-fuel | 2.750 | yes | 0.000 | - | 142.30 | 0.025 | 0.00 | 6.3e-05 | 0.294 |
| 16 | min-fuel | 2.389 | yes | 0.000 | - | 130.10 | 0.023 | 0.00 | 9.2e-05 | 0.278 |
| 17 | two-stage | 3.786 | yes | 1.824 | 1.823 | 175.99 | 0.035 | 1.89 | 6.4e-08 | 0.526 |
| 18 | two-stage | 3.107 | yes | 0.809 | 0.808 | 148.99 | 0.029 | 0.27 | 9.0e-08 | 0.500 |
| 19 | two-stage | 3.334 | yes | 1.239 | 1.238 | 154.99 | 0.031 | 2.09 | 7.3e-07 | 0.453 |

Landed 20/20 (17/17 on the pad center, 3/3 within d* + 5 cm); 20/20 certified (max relative gap 9.2e-05)
Fuel: mean 145.26 g (min 115.44, max 175.99); max thrust violation 0.0351 N; max glide violation 2.094 mm
Guidance time: median 0.276 s, max 0.526 s (case 0 includes the one-time compilation)
Real engine (||T|| clipped to [rho1, rho2]): 20/20 land; largest height at t_f 2.25 cm, largest speed 1.15 cm/s

