Question 5 of the report (Phase 3)
==================================

Files
  q5_section.tex                 replaces the Phase 3 placeholder block (from "% Phase 3: ..." to the end of 5.3)
  figures/q5_report_gcs_row.pdf  Figure: GCS corridors (five maps of controller A)
  figures/q5_report_failure.pdf  Figure: failure analysis, S03 seed 100
  figures/q5_report_gcs.pdf      the same GCS figure with all ten maps (2 x 5), if you have room (+3 cm)
  preview.tex                    stand-alone preview with the same 11 pt / A4 / 2.5 cm layout, to check the length

Packages: amsmath, amssymb, graphicx, booktabs (all standard).

Page limit. The section is written for at most 3 pages. Note that the 8-page limit counts everything except the
references, so Questions 1-4 must fit in 5 pages; in the current PDF they take a little more than 7, and pages
beyond the 8th (including the appendices) will not be graded.

Reproducing the numbers (starter_kit folder, conda env "env")
  python scripts/q5_report_figures.py failure gcsrow gcs      the figures and the failure numbers
  python scripts/q5_validate.py v8s06 --splits train,public    the submitted controller on seeds 0-199 and public
  python scripts/q5_ablation_runs.py                           the ablations -> results/q5_abl8_*_train.json
  python scripts/q5_ablation_table.py                          the ablation table

References to add to the bibliography (plain author-year citations in the text)
  Deits, R. and Tedrake, R. (2015). Computing large convex regions of obstacle-free space through semidefinite
    programming. In Algorithmic Foundations of Robotics XI, Springer.
  Gurriet, T., Mote, M., Singletary, A., Nilsson, P., Feron, E. and Ames, A. D. (2020). A scalable safety critical
    control framework for nonlinear systems. IEEE Access, 8.
  Hewing, L. and Zeilinger, M. N. (2018). Stochastic model predictive control for linear systems using
    probabilistic reachable sets. In IEEE Conference on Decision and Control (CDC).
  Liu, C., Lin, C.-Y. and Tomizuka, M. (2018). The convex feasible set algorithm for real time optimization in
    motion planning. SIAM Journal on Control and Optimization, 56(4):2712-2733.
  Marcucci, T., Petersen, M., von Wrangel, D. and Tedrake, R. (2023). Motion planning around obstacles with convex
    optimization. Science Robotics, 8(84).
  Mayne, D. Q., Seron, M. M. and Rakovic, S. V. (2005). Robust model predictive control of constrained linear
    systems with bounded disturbances. Automatica, 41(2):219-224.
  Mohajerin Esfahani, P. and Kuhn, D. (2018). Data-driven distributionally robust optimization using the
    Wasserstein metric: performance guarantees and tractable reformulations. Mathematical Programming, 171:115-166.
