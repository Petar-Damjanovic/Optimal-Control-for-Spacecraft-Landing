"""Hazard-aware LCvx cascade for Question 5: the tuned cascade (cascade_tuned.py) plus collision avoidance and
robust constraint tightening in its SOCP guidance.

Submitted configuration (CONFIG): GCS corridors (Marcucci et al.) as the collision-avoidance constraints, with SCP
half-planes as the fallback; Wasserstein-DRO CVaR margins (Kuhn et al.) as the robust tightening; a cap on the
planned lateral speed in the last 1.5 s before the gate, so that the vertical terminal descent starts without a
lateral swing (the main cause of hazard contacts next to the pad).

Collision avoidance. Every hazard and terrain segment (lander.geometry.obstacle_polygons) is inflated by the
lander's in-flight bounding box (R_X, R_Y) plus a margin: the box avoids a hazard iff its centre of mass avoids the
inflated polygon O_j (Minkowski sum, still convex).

SCP half-planes (guidance="scp", and the fallback). The exterior of O_j is nonconvex; around a reference position
rbar_k we replace it by the separating half-plane tangent to O_j at the closest point q_jk,
        n_jk . r_k >= n_jk . q_jk          (n_jk = unit normal from O_j towards rbar_k),
imposed at node k and, with the same half-plane, at node k+1, so that the whole chord between the nodes is clear.
Each half-plane excludes all of O_j (projection theorem): the linearization is an INNER, i.e. conservative,
approximation of the safe set, so every iterate whose slack is zero is collision-free at the nodes and chords.
The planner (lander.lcvx.LanderSOCP, n_obs = number of obstacles) keeps nonnegative slacks on these constraints
with a large penalty, so that the SOCP stays feasible; a plan with nonzero slack is rejected.

Reference trajectory. First SCP iterate of a time-to-go search: the shortest collision-free polyline from the
current position to the gate on the visibility graph of the inflated obstacles (hazard_geometry.Roadmap), resampled
equally in arc length; it chooses on which side of every hazard to pass. Later iterates: the previous SCP solution.
Shrinking-horizon replans: the previous plan, shifted by the elapsed time and stretched onto the new horizon.

GCS corridor guidance (guidance="gcs", gcs_planner.py, after Marcucci et al. 2022). The free space is covered once
by convex safe regions; the shortest path in the graph of convex sets picks the sequence of regions to fly through
(a global choice, certified by the convex relaxation). The SOCP then keeps every chord k -> k+1 inside one region
of that sequence: the region's faces enter as the half-planes of chord k (H = -A, b = -c). The regions are convex
subsets of the free space, so this is an exact convex restriction (conservative) and needs no SCP linearization.
Which region each chord uses is fixed before the solve (a monotone assignment along the sequence); it is updated
from the solution when a solve leaves slack. If no corridor plan exists, the planner falls back to SCP.

Robustness (robust="wdro", wdro.py, after Kuhn et al.): every half-plane, obstacle or corridor face, is tightened by
the Wasserstein-DRO CVaR margin of the tracking errors in the direction of its normal.
"""
import json
import os
import sys

import cvxpy as cp
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
# the starter kit's folder only as a last resort (local runs): in the leaderboard zip the completed lander/ package
# ships next to this file and must win over the server's own copy, whose Question 3-4 code is not filled in
sys.path.append(os.path.join(HERE, ".."))
from lander.geometry import obstacle_polygons          # noqa: E402
from lander.lcvx import LanderSOCP, is_lossless        # noqa: E402
from lander.params import P as PARAMS, R_X, R_Y, LEG_DOWN   # noqa: E402
from lander.wind import GustEstimator, known_wind            # noqa: E402
from lander.model import main_action                         # noqa: E402
from lander.scenarios import H as H_MAP                       # noqa: E402  (v6: height of the map, m)
from cascade_tuned import TunedCascade, CONFIG as TUNED_CONFIG   # noqa: E402
from hazard_geometry import inflate, closest_points, Roadmap, resample   # noqa: E402
from wdro import DRMargin, load_samples                                  # noqa: E402
from gcs_planner import decompose, GCSPlanner, faces                     # noqa: E402
from gust_kf import KalmanGust                                           # noqa: E402
from safety_filter import SafetyFilter, barrier_rows                     # noqa: E402

# hazard-avoidance settings on top of the tuned cascade's CONFIG, chosen on held-out training seeds 200-279
# (scripts/tune_q5.py, results/tune_q5.md); the environment variable HAZARD_CFG overrides any key (for tuning).
#   guidance  "gcs" corridors (GCS shortest path) or "scp" (separating half-planes, the first version)
#   margin    inflation beyond the lander's bounding box; 0: the robust margin comes from WDRO alone
#   robust    "wdro": Wasserstein-DRO CVaR margins (risk dr_eta, Wasserstein radius dr_eps in metres), or None
#   cone_vx   |v_x| cap (m/s) on the plan's last cone_vx_t seconds before the gate, or None
#   free_t    the cone and the cap leave the first free_t seconds of every plan free (they used to constrain the
#             current state: replans became infeasible and the lander looped until its tank was empty)
# Tested on seeds 200-279 and not adopted (paired differences in results/tune_q5.md, all off here): term_vx (switch
# guard, -3.1 +- 0.7), xtol_allow (gate tolerance from the lateral room, -1.3 +- 0.9), thrust_proj (thrust along the
# current axis: -1.1, more hazards; along the achievable axis "target": -0.9 +- 0.5), vx_max (planned lateral speed
# bound, 3 m/s: -0.8 +- 1.0, 4 m/s: -0.1 +- 0.7), thrust_vlim, gate_clear=False (guided descent into the S05
# canyon through its convex strip: -1.8 +- 0.9, the turn at the canyon mouth exceeds the tracking margin), term_kx
# (stronger lateral loop in the terminal descent: 1.0 -> -0.7 +- 0.6, 0.6 -> -0.4 +- 0.5), coast (engine-off arcs
# in the guidance: -2.0 +- 1.1, less fuel in open scenarios but no lateral authority near hazards), term_off with
# term_brake 3 (free fall then hard braking below the gate: -4.9 +- 1.0, crashes on the S08 ledge), tgo_margin
# 1.0 / 1.05 (-0.7 +- 1.0 / -1.1 +- 1.1), v_gate 1.6 (-0.5 +- 0.7), coast_hi (engine-off arcs only above every
# hazard with a powered final approach: room 1.5 m -1.8 +- 1.1, no floor -3.9 +- 1.3, no floor and 3 s powered
# -2.1 +- 1.0; 0.1-0.5 s less fuel per landing, but S05 canyon failures 8 -> 16), gust_kf (Kalman filter of the OU
# gust, gust_kf.py: 10-39 % smaller wind-estimate error, score -0.1 +- 0.9: S05 failures 8 -> 5, S02 1 -> 5),
# td_cut (engines off from touchdown on, TouchdownCutoff; paired against switch="good": at the first leg contact
# -19.1 +- 1.4, 143 crashes; once both legs touch, never relit, -1.6 +- 0.4, 17 off_pad).
CONFIG = dict(TUNED_CONFIG, margin=0.0, n_scp=3, n_scp_replan=1, slack_tol=1e-3, certify_search=True,
              gamma_haz=0.0, x_tol_haz=0.5, gate_clear=True, gate_zone=2.0, gate_pad=0.3, term_zone=2.0,
              plan_wind=True, cone_deg=75.0, theta_plan=25.0, lat_priority=True, term_xmax=1.0,
              robust="wdro", dr_eta=0.05, dr_eps=0.0025, guidance="gcs", gcs_kappa=0.5, gcs_iters=2, gate_margin=0.2,
              cone_vx=0.5, cone_vx_t=1.5, free_t=0.3, term_vx=None, xtol_allow=None, thrust_proj=False,
              thrust_vlim=None, vx_max=None, term_kx=None, term_vxr=0.3, term_off=False, coast=False,
              coast_hi=False, coast_clear=1.5, coast_final=2.0, coast_room=0.3, gust_kf=False,
              safety=None, safety_clear=0.1, safety_omega=3.0,
              # switch="good": the team's good-format controller (good_controller.py) where the engine cannot hover,
              # gravity is heavy or a narrow passage flanks the pad (S05, S07, S08); chosen on seeds 200-279 and
              # validated on seeds 0-199: 77.08 -> 79.87 (+2.79 +- 0.40 paired), failures 60 -> 24
              switch="good",
              # td_cut: engines off from touchdown on (TouchdownCutoff), "first" or "both" legs; None: off
              td_cut=None, td_xmargin=0.0,
              # good_cfg: overrides of the good-format controller's Configuration; switch="always": it everywhere
              # public_tuned: apply PUBLIC_TUNED[sid] (chosen on the public seeds, for the public leaderboard only)
              good_cfg=None, public_tuned=False,
              # term_mpc: stochastic tube MPC on the lateral axis of the terminal descent (landing_mpc.py); None: off;
              # term_mpc_gust: only in scenarios whose gust std is at least this (None: everywhere)
              # v5 (2026-11-25): validated on seeds 0-199 with scenario_tuned: 79.87 -> 81.08 (+1.22 +- 0.28 paired),
              # failures 24 -> 11 (S03 9 -> 1, S02 6 -> 2); public 80.17 -> 81.89 (results/q5_v5_report.md)
              term_mpc=True, term_mpc_gust=None,
              # scenario_tuned: apply SCENARIO_TUNED[sid] (per-scenario settings confirmed on unseen seeds)
              scenario_tuned=True,
              # thrust_vlim_y: height above which thrust_vlim caps the vertical thrust (no climb into the shear wind)
              thrust_vlim_y=-1e9,
              # ===== BEGIN ADDED (v6): saturation-aware allocation and the map top =====
              # alloc="vprio": when the commanded thrust direction is beyond the tilt limit (or points down), fly the
              # clipped tilt with the thrust that keeps the commanded VERTICAL component (prioritized allocation, as
              # in PX4's position controller) instead of |a_cmd|, which turns an unreachable lateral demand into a
              # climb; None: the cascade's allocation
              # ceil_guard: barrier on the map top (the episode ends "out" above it): cut the main engine while the
              # climb could not be stopped ceil_guard metres below it with the engine at its 50 % minimum (which
              # nearly hovers, so only a free fall brakes a climb quickly); None: off
              # ceil_plan: plans stay ceil_plan metres below the map top (None: 2 m, the base class limit)
              # v6 (2026-11-25): ceil_guard=3.0 chosen on seeds 200-279 (vs v5: 1 m +0.14 +- 0.15, 2 m +0.42 +- 0.23,
              # 2.5 m +0.35 +- 0.30, 3 m +0.66 +- 0.27, 4 m +0.57 +- 0.29; ceil_plan 3 m -0.40 +- 0.31, 4-5 m far worse;
              # alloc="vprio" -0.38 +- 0.49), validated on seeds 0-199: 81.08 -> 81.52 (+0.43 +- 0.16 paired), failures
              # 11 -> 6 (S10 5 -> 3, S02 2 -> 0, S09 1 -> 0); public 81.89 -> 81.84 (-0.06 +- 0.10)
              alloc=None, ceil_guard=3.0, ceil_plan=None,
              # ===== END ADDED (v6) =====
              # ===== BEGIN ADDED (v7): thrust smoothing in the plans =====
              # thrust_smooth: the plan's first thrust stays within smooth_cone degrees of the current body axis, thrust
              # changes between nodes are penalised and the lateral change per node is bounded (the good-format
              # controller's planner does this): a replan then never asks for a thrust reversal that the attitude needs
              # 0.6-0.8 s to fly (the start of the S10 climb-outs and side exits); False: off. Tested on S10 and NOT
              # adopted: -9.8 +- 3.2 (seeds 200-279) and -10.7 +- 2.2 (400-599), failures 0 -> 5 and 0 -> 14 (20 deg:
              # the same): our tracker needs plans that react to the gusts at once
              thrust_smooth=False, smooth_cone=12.0,
              # ===== END ADDED (v7) =====
              # ===== BEGIN ADDED (v8): replanning on drift =====
              # replan_drift / replan_wind: besides the fixed period (replan_every), replan as soon as the lander is more
              # than replan_drift metres from its plan, or the gust estimate differs from the plan's forecast by more
              # than replan_wind m/s^2, at most once every replan_min steps; None: off
              replan_drift=None, replan_wind=None, replan_min=5,
              # ===== END ADDED (v8) =====
              # ===== BEGIN ADDED (report ablations, Question 5.3; the defaults change nothing) =====
              # hazards=False: rocks and no-fly zones are removed from every constraint of both controllers (terrain
              # kept); the choice of controller still uses the full map. good_extra: Configuration overrides of the
              # good-format controller applied on top of the per-scenario good_cfg (e.g. {"robust": false})
              hazards=True, good_extra=None)
              # ===== END ADDED (report ablations) =====

# Per-scenario settings found on the public seeds that ALSO held on two independent sets of unseen seeds (paired):
# seeds 0-199 and seeds 200-279. S01 coast +1.1 / +1.18 +- 0.20; S04 tgo 1.2 + replans every 0.8 s +2.4 / +2.03 +- 0.44;
# S07 +0.4 / +0.86 +- 0.36 and S08 +0.5 / +0.72 +- 0.14 (good-format controller settings). S09 (coast) did not hold.
SCENARIO_TUNED = {
    "S01": dict(switch=None, coast=True),
    "S04": dict(switch=None, tgo_margin=1.2, replan_every=40),
    "S07": dict(switch="always", good_cfg=dict(replan_steps=15, attitude_delay=0.1)),
    "S08": dict(switch="always", good_cfg=dict(N=40, replan_steps=15, clearance=0.05)),
    # ===== BEGIN ADDED (v7, 2026-11-26): fuel settings screened on seeds 200-279 and confirmed on seeds 400-599 =====
    # (validated on seeds 0-199: S05 +1.6 +- 0.1, S09 +3.9 +- 0.3, overall 81.52 -> 82.07, no new failures; public
    # 81.84 -> 82.54; no S10 setting held: tgo_margin 1.0, replan_every 40 / 15, tgo 1.05, cap window and level)
    # S05: the good-format controller without its attitude-delay padding (it hovers above the canyon until centred
    # within the padded walls): +1.52 +- 0.21 / +1.45 +- 0.13, no failures in 280 episodes
    "S05": dict(good_cfg=dict(attitude_delay=0.0)),
    # S09: coasting arcs (with the v6 barrier and descent MPC; it did not hold before them): +3.29 +- 0.31 /
    # +5.21 +- 0.64, no failures in 280 episodes
    "S09": dict(coast=True),
    # ===== END ADDED (v7) =====
    # ===== BEGIN ADDED (v8, 2026-11-26): screened on the never-used seeds 600-799, confirmed on 800-999 =====
    # S06: replan every 0.8 s instead of 0.5 s (fewer re-optimizations from noisy states, 0.15-0.25 s less fuel per
    # landing): S06 +0.99 +- 0.52 (600-799), +0.71 +- 0.10 (800-999), +1.2 +- 0.5 (0-199, failures 1 -> 0), +1.3
    # (public). Not adopted from the same screens: replanning every 0.3 s or 0.8 s everywhere, replanning on drift
    # (replan_drift 0.5: +0.11 / +0.23, then -0.05 +- 0.09 on 0-199), a slower touchdown target (v_td 0.8 / 0.9)
    "S06": dict(replan_every=40),
    # ===== END ADDED (v8) =====
}

# Per-scenario settings chosen ON THE PUBLIC SEEDS 1000-1009 (scripts/q5_public_tune.py), at the user's request, to
# maximize the public leaderboard: an overfit by construction. Used only by submission_public.py (public_tuned=True).
# Single changes screened on all scenarios, then combinations of each scenario's top three (results/q5_public_select.md):
# public score 80.17 (submitted CONFIG) -> 84.06 on the same 100 episodes.
PUBLIC_TUNED = {
    "S01": dict(switch=None, coast=True),
    "S02": dict(switch=None, v_td=1.6, free_t=0.5, guidance="scp"),
    "S03": dict(switch=None, free_t=0.5),
    "S04": dict(switch=None, tgo_margin=1.2, replan_every=40),
    "S05": dict(switch=None, gate_pad=0.1, v_td=1.3),
    "S06": dict(switch=None, tgo_margin=1.0, coast=True),
    "S07": dict(switch="always", good_cfg=dict(replan_steps=15, attitude_delay=0.1)),
    "S08": dict(switch="always", good_cfg=dict(N=40, replan_steps=15, clearance=0.05)),
    "S09": dict(switch=None, coast=True, tgo_margin=1.2),
    "S10": dict(switch=None, v_td=1.6, tgo_margin=1.0),
}


class HazardCascade(TunedCascade):
    name = "LCvx cascade with GCS / SCP hazard avoidance and WDRO margins"

    def __init__(self, spec, margin=0.2, n_scp=3, n_scp_replan=1, slack_tol=1e-3, certify_search=True,
                 theta_plan_deg=25.0, gamma_deg=30.0, term_zone=2.0, plan_wind=False, cone_deg=None,
                 lat_priority=False, term_xmax=None, robust=None, dr_eta=0.05, dr_eps=0.005, guidance="scp",
                 gcs_kappa=0.5, gcs_iters=2, cone_vx=None, cone_vx_t=2.0, term_vx=None, free_t=0.0,
                 thrust_proj=False, thrust_vlim=None, vx_max=None, term_kx=None, term_vxr=0.3, term_off=False,
                 coast=False, coast_hi=False, coast_clear=1.5, coast_final=2.0, coast_room=0.3, gust_kf=False,
                 safety=None, safety_clear=0.1, safety_omega=3.0, term_mpc=None, thrust_vlim_y=-1e9,
                 alloc=None, ceil_guard=None, ceil_plan=None, thrust_smooth=False, smooth_cone=12.0,
                 replan_drift=None, replan_wind=None, replan_min=5, **kw):
        # ===== BEGIN ADDED (v8): replanning on drift (see _step) =====
        self.replan_drift, self.replan_wind, self.replan_min = replan_drift, replan_wind, replan_min
        # ===== END ADDED (v8) =====
        # ===== BEGIN ADDED (v6): saturation-aware allocation, barrier on the map top =====
        self.alloc, self.ceil_guard = alloc, ceil_guard
        self.y_out = H_MAP + 3.0 - (spec["pad"][2] + LEG_DOWN)     # the episode ends "out" above this height
        # ===== END ADDED (v6) =====
        super().__init__(spec, theta_plan_deg=theta_plan_deg, gamma_deg=gamma_deg, **kw)
        self.term_zone, self.plan_wind, self.term_vx = term_zone, plan_wind, term_vx
        # free_t: the approach cone and the lateral-speed cap only constrain nodes at least free_t seconds into the
        # plan (the current state is fixed: constraining it makes every replan infeasible once it violates them);
        # thrust_proj: throttle from the commanded acceleration projected on the current thrust axis
        self.free_t, self.thrust_proj, self.cone_t = free_t, thrust_proj, 2.0
        self.thrust_vlim = thrust_vlim
        self.thrust_vlim_y = thrust_vlim_y     # the cap only applies above this height (the climbs out of the map)
        self.term_kx, self.term_vxr = term_kx, term_vxr      # lateral loop of the terminal descent (None: 0.3 / 0.3)
        self.term_off = term_off                             # engine off while falling above the braking profile
        # term_mpc: lateral axis of the terminal descent by the stochastic tube MPC of landing_mpc.py (50 Hz QP with
        # exact per-height hazard intervals, OU gust forecast and probabilistic-reachable-set tightening)
        self.mpc = None
        if term_mpc:
            from landing_mpc import LateralMPC
            self.mpc = LateralMPC(spec, **(term_mpc if isinstance(term_mpc, dict) else {}))
        # coast: where the engine can hover, the guidance may still switch it off. The thrust set {0} U [rho1, rho2]
        # is then taken as the convex ball ||T|| <= rho2 (no relaxation needed): the SOCP chooses coast and burn
        # arcs (bang-off-bang), instead of idling at the 50 % minimum for the whole flight
        self.coast = coast
        self.lat_priority, self.term_xmax = lat_priority, term_xmax
        # Wasserstein DRO margins on every separating half-plane (wdro.py); None = nominal half-planes
        self.drm = None
        if robust == "wdro":
            samples = load_samples(spec.get("sid", ""))
            if samples is not None:
                self.drm = DRMargin(samples, eta=dr_eta, eps=dr_eps)
        if plan_wind and self.est is None:
            self.est = GustEstimator(spec)
        # Kalman filter of the OU gust instead of the fixed 0.4 s filter (gust_kf="hover": only where the engine can
        # hover, i.e. not where it pulses through the descent)
        if gust_kf and self.est is not None and (gust_kf is True or self.a_min(self.p.m_dry) < -self.g):
            self.est = KalmanGust(spec)
        self.margin, self.n_scp, self.n_scp_replan = margin, n_scp, n_scp_replan
        self.slack_tol, self.certify_search = slack_tol, certify_search
        polys, self.kinds = obstacle_polygons(spec)
        self.obstacles = [inflate(P, R_X + margin, R_Y + margin) for P in polys]
        c = 0.5 * (spec["pad"][0] + spec["pad"][1])
        lim = ((0.8 - c, 20.0 - 0.8 - c), 400 / 30.0 + 1.0 - (spec["pad"][2] + 0.6))
        # ===== BEGIN ADDED (v6): plans stay ceil_plan metres below the map top =====
        if ceil_plan is not None:
            lim = (lim[0], min(lim[1], self.y_out - ceil_plan))
        # ===== END ADDED (v6) =====
        self.n_slots = len(self.obstacles)
        # GCS corridors: safe convex regions, their graph and its convex relaxation, built once per scenario
        self.gcs, self.gcs_iters = None, gcs_iters
        if guidance == "gcs":
            self.regions = decompose(self.obstacles, (lim[0], (-1.0, lim[1])), first_seeds=[(0.0, self.y_gate)])
            gcs = GCSPlanner(self.regions, goal=(0.0, self.y_gate), kappa=gcs_kappa)
            if gcs.tgt:                                      # some region contains the gate
                self.gcs = gcs
                self.n_slots = max(self.n_slots, max(len(faces(R)[0]) for R in self.regions))
                # corridor half-planes of every region, padded to n_slots with 0 . r >= -1, robust margins included
                self.reg_H, self.reg_b = [], []
                for R in self.regions:
                    A, cf = faces(R)
                    H, b = np.zeros((self.n_slots, 2)), -np.ones(self.n_slots)
                    H[:len(A)], b[:len(A)] = -A, -cf + (self.drm(-A) if self.drm is not None else 0.0)
                    self.reg_H.append(H)
                    self.reg_b.append(b)
                self.gcs.plan(np.array([0.0, lim[1] - 1.0]))   # compile the relaxation now (DPP), not in flight
        # the base class planner plus one set of half-planes (with slacks) per obstacle or corridor face
        # (with plan_wind, the known altitude shear enters the dynamics: v_x' = u_x + w_mean + (s/10)(y + LEG_DOWN) + xi)
        self.G = LanderSOCP(self.p, self.N, self.g, mode="fuel", terminal="gate", theta_max_deg=theta_plan_deg,
                            gamma_deg=gamma_deg, glide_from=1, thrust_frac=self.derate, y_gate=self.y_gate,
                            v_gate=self.v_gate, x_tol=self.x_tol, n_obs=self.n_slots, map_limits=lim,
                            shear=float(self.wind.get("shear", 0.0)) if plan_wind else 0.0, cone_deg=cone_deg)
        self._capw, self.cap_t = None, cone_vx_t
        if cone_vx is not None:
            # on the nodes of the last cone_vx_t seconds |v_x,k| <= cone_vx (linear): the plan reaches the terminal
            # switch descending almost vertically, so the terminal descent does not start with a lateral swing
            G = self.G
            self._capw = cp.Parameter(self.N + 1, nonneg=True, name="cap_window", value=np.zeros(self.N + 1))
            G.prob = cp.Problem(G.prob.objective,
                                G.prob.constraints + [cp.multiply(self._capw, cp.abs(G.v[:, 0])) <= cone_vx])
        self._vxw, self.vx_max = None, vx_max
        if vx_max is not None:
            # planned lateral speed |v_x,k| <= max(vx_max, |v_x,0| - 3 t_k): the tracker, whose lateral authority is
            # limited by the tilt limit and the attitude loop, can stop before a map edge close to the pad; the bound
            # starts at the current speed and decreases at 3 m/s^2, so the current state never makes it infeasible
            G = self.G
            self._vxw = cp.Parameter(self.N + 1, nonneg=True, name="vx_bound", value=np.full(self.N + 1, 1e3))
            G.prob = cp.Problem(G.prob.objective, G.prob.constraints + [cp.abs(G.v[:, 0]) <= self._vxw])
        # coast_hi: engine-off arcs only HIGH above every hazard (coast_clear above the highest inflated obstacle) and
        # never in the plan's last coast_final seconds. Per interval: thrust floor 0 on those arcs (rho1 elsewhere),
        # the log-mass upper bound counts only the burn time, and y_k >= that altitude on the arcs' nodes (linear):
        # a coast arc cannot drift into anything, and the approach near the hazards stays powered
        self.coast_hi, self.coast_final, self.coast_room = coast_hi, coast_final, coast_room
        self.h_safe = max(float(np.max(O[:, 1])) for O in self.obstacles) + coast_clear
        self._hfloor = None
        if coast_hi:
            G = self.G
            self._hfloor = cp.Parameter(self.N + 1, name="h_floor", value=np.full(self.N + 1, -1e3))
            G.prob = cp.Problem(G.prob.objective, G.prob.constraints + [G.r[:, 1] >= self._hfloor])
            G.coast_mask = None
            orig = G.set_time

            def set_time(tgo, m0, _orig=orig, _G=G):
                t = _orig(tgo, m0)
                mask = _G.coast_mask
                if mask is not None and mask.any():
                    a1 = np.array(_G.a1.value, float)
                    a1[mask] = 0.0                                   # engine may be off on these intervals
                    _G.a1.value = a1
                    burn = np.r_[0.0, np.cumsum(np.where(mask, 0.0, tgo / _G.N))]
                    _G.zhi.value = np.log(m0 - _G.p.alpha * _G.p.rho1 * burn)   # min burn before node k
                return t
            G.set_time = set_time
        # ===== BEGIN ADDED (v7): thrust smoothing in the plans (parameters set in _solve) =====
        self._u0 = None
        if thrust_smooth:
            G = self.G
            self._u0 = cp.Parameter(2, name="u_now", value=np.array([0.0, 9.0]))      # current thrust acceleration
            self._b0 = cp.Parameter(2, name="axis_now", value=np.array([0.0, 1.0]))   # current body axis
            self._dux = cp.Parameter(nonneg=True, name="du_x", value=1.0)             # lateral change per node
            G.prob = cp.Problem(
                cp.Minimize(G.prob.objective.args[0] + 0.12 * cp.sum_squares(G.u[1:] - G.u[:-1])
                            + 0.08 * cp.sum_squares(G.u[0] - self._u0)),
                G.prob.constraints + [cp.abs(G.u[1:, 0] - G.u[:-1, 0]) <= self._dux,
                                      self._b0 @ G.u[0] >= np.cos(np.radians(smooth_cone)) * cp.norm(G.u[0])])
            assert G.prob.is_dcp(dpp=True)
        # ===== END ADDED (v7) =====
        # safety: control-barrier-function filter on the thrust command (safety_filter.py), in the terminal descent
        # ("terminal") or in every phase ("all"); obstacles inflated by the box + safety_clear, gust-sized margins
        # (one-sided 95 % gust quantile + model error; larger in a narrow passage), as in the good-format controller
        self.safety, self.safety_omega, self.safety_limits = safety, safety_omega, lim[0]
        if safety:
            self.safe_obstacles = [inflate(P, R_X + safety_clear, R_Y + safety_clear) for P in polys]
            n_terrain = sum(b[0] - a[0] > 1e-6 for a, b in zip(spec["terrain"][:-1], spec["terrain"][1:]))
            self.is_terrain = np.arange(len(polys)) < n_terrain
            raised = [P for P in polys[n_terrain:] if P[:, 1].max() > 1.4]
            left = [P[:, 0].max() for P in raised if P[:, 0].max() < 0]
            right = [P[:, 0].min() for P in raised if P[:, 0].min() > 0]
            narrow = bool(left and right and min(right) - max(left) < 3.8)
            gust = (3.0 if narrow else 1.65) * float(spec["wind"].get("gust_std", 0.0))
            err = (0.7, 0.8) if narrow else (0.35, 0.4)
            self.safety_delta = (gust + err[0], err[1])
            self.filter = SafetyFilter(len(polys) + 2)
        self.roadmap = Roadmap(self.obstacles, bounds=(lim[0], (-0.5, lim[1] - 1.5)), goal=(0.0, self.y_gate))
        self.reset()

    def _safe(self, s, u):
        """The thrust acceleration closest to u that satisfies the barrier conditions (safety_filter.py)."""
        skip = self.is_terrain if self.phase == "TERMINAL" else np.zeros(len(self.safe_obstacles), bool)
        H, rhs = barrier_rows(s, self.safe_obstacles, skip, float(self.w_hat), self.g, *self.safety_delta,
                              omega=self.safety_omega, limits=self.safety_limits)
        return self.filter.solve(np.asarray(u, float), H, rhs, 0.99 * self.p.F / s[6],
                                 np.array([-np.sin(s[4]), np.cos(s[4])]))

    def reset(self):
        super().reset()
        self._ref = None
        self._mode, self._seq = "scp", None     # guidance of the plan being computed (corridor: region sequence)
        self.gcs_log = []                       # (k, GCS result) of every corridor query, for the analysis
        self.history = []                      # (k, plan) of every accepted plan, for the failure analysis

    def _go_terminal(self, s):
        """Start the vertical terminal descent below the gate, or within term_zone metres above it when the plan is
        about to end or has been lost (the base class uses an absolute 3 m, i.e. term_zone = 2 for a 1 m gate)."""
        if self.term_xmax is not None and abs(s[0]) > self.term_xmax:
            return False                     # far to the side of the pad: replan rather than descend vertically
        left = np.inf if self.plan is None else self.plan["tgo"] - self.k_since / 50
        if self.term_vx is not None and self.k > 0 and abs(s[2]) > self.term_vx and s[1] > self.y_gate - 0.5:
            # moving sideways too fast for the vertical descent (with a raised gate, a plan may cross the gate height
            # on its way to the gate): keep flying a plan, which reaches the gate with v_x = 0; if the current plan is
            # about to end, drop it so that a new one is searched from the current state at this step
            if self.plan is not None and left < 0.6:
                self.plan = None
            return False
        if s[1] < self.y_gate + 0.1:
            return True
        if self.k == 0 or s[1] >= self.y_gate + self.term_zone:
            return False
        return self.plan is None or left < 0.6

    def _terminal(self, s):
        """Terminal descent of the tuned cascade (braking profile, or the gate speed), with an optional stronger
        lateral loop: v_x,ref = clip(-term_kx x, +-term_vxr) instead of clip(-0.3 x, +-0.3). Light gravity keeps the
        provided pulse law."""
        if self.mpc is not None and self.a_min(s[6]) < -self.g:
            return self._terminal_mpc(s)
        if (self.term_kx is None and not self.term_off) or self.a_min(s[6]) >= -self.g:
            return super()._terminal(s)
        kx, vxr = (0.3, 0.3) if self.term_kx is None else (self.term_kx, self.term_vxr)
        vx_ref = float(np.clip(-kx * s[0], -vxr, vxr))
        reserve = self.derate * self.p.rho2 / s[6] + self.g
        if self.term_brake > 0 and reserve >= self.brake_margin * self.term_brake:
            speed = np.sqrt(self.v_td ** 2 + 2.0 * self.term_brake * max(s[1], 0.0))
            v_ref = np.array([vx_ref, -speed])
            a_cmd = np.array([0.0, -self.g + self.term_brake]) + np.array([2.0, 3.0]) * (v_ref - s[2:4])
            # term_off: descending more than 0.2 m/s slower than the braking profile: cut the engine and fall (a free
            # fall costs no fuel), re-light on the profile and brake down it -- a late, hard braking burn
            if self.term_off and s[1] > 0.3 and s[3] > -speed + 0.2:
                return self._to_action(s, a_cmd, engine=False)
        else:
            v_ref = np.array([vx_ref, -self.v_gate])
            a_cmd = np.array([0.0, -self.g]) + np.array([2.0, 3.0]) * (v_ref - s[2:4])
        return self._to_action(s, a_cmd, engine=True)

    def _terminal_mpc(self, s):
        """Terminal descent with the lateral axis from the stochastic tube MPC (landing_mpc.py); the vertical axis
        keeps the braking profile (or the gate speed), whose predicted heights fix the hazard interval of every node."""
        from landing_mpc import vertical_profile
        from lander.wind import engine_powers
        a_min, a_max = self.a_min(s[6]), self.derate * self.p.rho2 / s[6]
        reserve = a_max + self.g
        brake = self.term_brake > 0 and reserve >= self.brake_margin * self.term_brake
        if brake:
            speed = np.sqrt(self.v_td ** 2 + 2.0 * self.term_brake * max(s[1], 0.0))
            a_y = -self.g + self.term_brake + 3.0 * (-speed - s[3])
        else:
            a_y = -self.g + 3.0 * (-self.v_gate - s[3])
        prof = vertical_profile(s[1], s[3], self.g, a_min, a_max, self.term_brake if brake else 0.0, self.v_td,
                                v_gate=None if brake else self.v_gate)
        pm, _ = engine_powers(self.a_prev)
        a_lat = -self.p.F * pm * np.sin(s[4]) / s[6]
        xi = float(self.est.xi_hat) if self.est is not None else 0.0
        u = self.mpc.solve(s, xi, a_lat, *prof)
        if u is None:                                    # solver failure: the provided lateral loop
            a_x = 2.0 * (float(np.clip(-0.3 * s[0], -0.3, 0.3)) - s[2])
        else:                                            # u is the thrust's lateral acceleration; _to_action
            a_x = u + (self.w_hat if self.wind_ff else 0.0)  # subtracts the wind estimate again (wind_ff)
        return self._to_action(s, np.array([a_x, a_y]), engine=True)

    # ------------------------------------------------------------------ references for the linearization
    def _search(self, s, refine=6):
        if getattr(self, "gcs", None) is not None:      # corridor through the GCS shortest path, if one exists
            res = self.gcs.plan(s[:2])
            self.gcs_log.append((self.k, res))
            if res is not None:
                self._mode, self._seq, self._ref = "gcs", list(res["seq"]), ("path", res["waypoints"])
                plan = super()._search(s, refine)
                if plan is not None:
                    return plan
        self._mode, self._seq = "scp", None
        path = self.roadmap.path(s[:2]) if hasattr(self, "roadmap") else None
        self._ref = ("path", path if path is not None else np.array([s[:2], (0.0, self.y_gate)]))
        return super()._search(s, refine)

    def _replan(self, s):
        if self.plan is not None:
            self._ref = ("plan", self.plan, self.k_since / 50.0)
            self._mode, self._seq = self.plan.get("mode", "scp"), self.plan.get("seq")
        new = super()._replan(s)
        if new is not None:
            self.history.append((self.k, new))
        return new

    def _guess(self, s, tgo):
        if self._ref is not None and self._ref[0] == "plan":
            _, plan, te = self._ref
            rem = max(plan["tgo"] - te, 1e-3)
            t_new = np.arange(self.N + 1) * tgo / self.N
            t_old = np.minimum(te + t_new * rem / tgo, plan["tgo"])
            t_nodes = np.arange(self.N + 1) * plan["dt"]
            pbar = np.c_[np.interp(t_old, t_nodes, plan["p"][:, 0]), np.interp(t_old, t_nodes, plan["p"][:, 1])]
        else:
            path = self._ref[1] if self._ref is not None else np.array([s[:2], (0.0, self.y_gate)])
            pbar = resample(path, self.N)
        pbar[0] = s[:2]
        return pbar

    def halfspaces(self, pbar):
        """One (normals (N+1, 2), offsets (N+1,)) pair per inflated obstacle: n_jk . r_k >= b_jk."""
        hs = []
        for O in self.obstacles:
            q, _, n = closest_points(O, pbar)
            b = np.sum(n * q, axis=1)
            if self.drm is not None:                    # robust: n . r >= b + CVaR_eta(-n . xi) + eps / eta
                b = b + self.drm(n)
            hs.append((n, b))
        pad = (np.zeros((self.N + 1, 2)), -np.ones(self.N + 1))          # unused slots: 0 . r >= -1
        return hs + [pad] * (self.n_slots - len(hs))

    # ------------------------------------------------------------------ GCS corridor
    def _inside(self, region, P, tol=1e-6):
        """Which points of P satisfy the (possibly tightened) corridor half-planes of `region`."""
        return np.all(P @ self.reg_H[region].T >= self.reg_b[region] - tol, axis=1)

    def _assign(self, pbar):
        """Monotone assignment sigma of the chords k -> k+1 of the reference pbar to the region sequence: each chord
        goes to the furthest region containing both of its ends (else its start), advancing by at most one region
        per node; the last node goes to the last region, which contains the gate. Chord 0 starts at the current
        state and is not constrained, so the assignment starts at node 1 (regions already left are skipped)."""
        seq, N = self._seq, self.N
        m = len(seq)
        ins = np.array([self._inside(r, pbar) for r in seq])           # (m, N + 1)
        both = ins & np.c_[ins[:, 1:], ins[:, -1:]]                      # chord k: nodes k and k + 1

        def pick(k, lo, hi):
            for M in (both, ins):
                for i in range(hi, lo - 1, -1):
                    if M[i, k]:
                        return i
            return None

        sigma = np.zeros(N + 1, int)
        cur = pick(1, 0, m - 1)
        cur = 0 if cur is None else cur
        sigma[:2] = cur
        for k in range(2, N + 1):
            i = pick(k, cur, min(cur + 1, m - 1))
            cur = sigma[k] = cur if i is None else i
        sigma[N] = m - 1
        for k in range(N - 1, 0, -1):
            sigma[k] = max(sigma[k], sigma[k + 1] - 1)
        return sigma

    def _corridor(self, sigma):
        """Half-plane slots of the corridor: chord k must lie in region seq[sigma[k]]."""
        idx = [self._seq[i] for i in sigma]
        H = np.stack([self.reg_H[r] for r in idx], axis=1)              # (n_slots, N + 1, 2)
        b = np.stack([self.reg_b[r] for r in idx], axis=1)              # (n_slots, N + 1)
        return [(H[j], b[j]) for j in range(self.n_slots)]

    # ------------------------------------------------------------------ SCP / corridor SOCP
    def _solve(self, s, tgo, certify=True):
        if not hasattr(self, "roadmap"):                       # during the base class constructor
            return super()._solve(s, tgo, certify)
        self.log["n_solves"] += 1
        pbar = self._guess(s, tgo)
        corridor = self._mode == "gcs" and self._seq is not None
        if corridor:                   # exact convex restriction: re-solve only to re-assign chords after slack
            iters = self.gcs_iters
        else:
            iters = self.n_scp_replan if (self._ref is not None and self._ref[0] == "plan") else self.n_scp
        wind, xi0 = None, 0.0
        if self.plan_wind:          # known wind (mean + constant part of the shear) + forecast of the current gust
            xi0 = self.est.xi_hat
            t_mid = (np.arange(self.N) + 0.5) * tgo / self.N
            wind = (self.wind["mean"] + self.wind.get("shear", 0.0) * LEG_DOWN / 10.0
                    + xi0 * np.exp(-t_mid / self.wind["gust_tau"]))
        t_nodes = np.arange(self.N + 1) * tgo / self.N
        if self._capw is not None:                     # nodes inside the lateral-speed cap window
            self._capw.value = (t_nodes >= max(tgo - self.cap_t, self.free_t) - 1e-9).astype(float)
        if self._vxw is not None:
            self._vxw.value = np.maximum(self.vx_max, abs(s[2]) - 3.0 * t_nodes) + 1e-6
        if self._hfloor is not None:               # coast arcs allowed: a prefix of the plan, only when high now
            mask = np.zeros(self.N, bool)
            if self.hover_possible and s[1] >= self.h_safe + self.coast_room:
                mask = t_nodes[:-1] < tgo - self.coast_final - 1e-9
            self.G.coast_mask = mask if mask.any() else None
            hf = np.full(self.N + 1, -1e3)
            if mask.any():
                K = int(np.max(np.nonzero(mask)[0])) + 1             # intervals 0..K-1 -> nodes 1..K stay high
                hf[1:K + 1] = self.h_safe
            self._hfloor.value = hf
        # ===== BEGIN ADDED (v7): thrust smoothing: the current thrust and body axis =====
        if getattr(self, "_u0", None) is not None:
            from lander.wind import engine_powers
            pm, _ = engine_powers(self.a_prev)
            axis = np.array([-np.sin(s[4]), np.cos(s[4])])
            self._u0.value = self.p.F * pm / s[6] * axis
            self._b0.value = axis
            self._dux.value = 7.0 * tgo / self.N
        # ===== END ADDED (v7) =====
        t_cone = min(self.cone_t, tgo - self.free_t)   # cone on the nodes t >= max(tgo - 2 s, free_t)
        sol = None
        for it in range(iters):
            hs = self._corridor(self._assign(pbar)) if corridor else self.halfspaces(pbar)
            sol = self.G.solve(s[:4], tgo, s[6], wind=wind, halfspaces=hs, t_cone=t_cone,
                               allow_off=(not self.hover_possible) or self.coast)
            if sol is None:
                return None
            moved = float(np.max(np.abs(sol.p[1:] - pbar[1:])))
            pbar = sol.p.copy()
            if sol.slack <= self.slack_tol and (corridor or moved < 0.05):
                break
        if sol.slack > self.slack_tol:                          # a hazard constraint is still violated
            return None
        if certify and self.certify_search and getattr(self, "_u0", None) is None:   # v7: not with thrust_smooth
            if (self.coast or self.coast_hi) and self.hover_possible:   # certificate on the burn arcs only
                on = sol.sigma > 0.05 * self.a_min(s[6])
                if np.any(on) and np.max(sol.relaxation_gap[on] / sol.sigma[on]) > 1e-3:
                    return None
            elif not is_lossless(sol, 1e-3):
                return None
        return dict(kind="lcvx", tgo=tgo, dt=tgo / self.N, p=sol.p, v=sol.v, a=sol.u, m=np.exp(sol.z), sol=sol,
                    xi0=xi0, mode="gcs" if corridor else "scp", seq=self._seq if corridor else None)

    # ===== BEGIN ADDED (v8): replanning on drift =====
    def _step(self, s):
        """The cascade's step (lander/controllers.py) with an extra replanning trigger: besides every replan_every
        steps, replan when the lander has drifted more than replan_drift metres from its plan's reference, or when the
        gust estimate has moved more than replan_wind m/s^2 away from the forecast the plan was made with, at most once
        every replan_min steps. With both triggers None (the default) this is exactly the cascade's step."""
        if self.phase == "TERMINAL":
            return self._terminal(s)
        due = self.plan is None or self.k_since >= self.replan_every
        if not due and self.k_since >= self.replan_min:
            if self.replan_drift is not None:
                _, p_ref, _, _ = self._reference(s)
                due = float(np.linalg.norm(p_ref - s[:2])) > self.replan_drift
            if not due and self.replan_wind is not None and self.est is not None:
                xi_plan = self.plan.get("xi0", 0.0) * np.exp(-(self.k_since / 50.0) / self.wind["gust_tau"])
                due = abs(float(self.est.xi_hat) - xi_plan) > self.replan_wind
            if due:
                self.log["drift_replans"] = self.log.get("drift_replans", 0) + 1
        if self.k >= self.k_next and due:
            new = self._replan(s)
            self.k_next = self.k + (1 if new is not None else 10)        # cool-down after a failure
            if new is not None:
                self.plan, self.k_since = new, 0
            elif self.plan is not None and self.plan["tgo"] - self.k_since / 50 > 0.3:
                pass                                                     # keep the last valid plan
            else:
                self.plan = None
        if self.plan is None:
            return self._fallback(s)
        return self._track(s)
    # ===== END ADDED (v8) =====

    def _track(self, s):
        """With coast (engine able to hover): on an interval where the plan's thrust is below half the engine's
        minimum, the plan coasts: engine off, attitude already pointed along the next burn. Elsewhere: the cascade's
        PD tracking. The 0.5 s replanning from the measured state absorbs the drift of a coast arc."""
        if (self.coast or self.coast_hi) and self.hover_possible and self.plan is not None:
            i, p_ref, v_ref, a = self._reference(s)
            lim = 0.5 * self.a_min(s[6])
            if np.linalg.norm(a) < lim:
                nxt = [k for k in range(i, self.N) if np.linalg.norm(self.plan["a"][k]) >= lim]
                ak = self.plan["a"][nxt[0]] if nxt else np.array([0.0, 1.0])
                return self._to_action(s, np.array([0.0, -self.g]), engine=False,
                                       theta_ff=float(np.arctan2(-ak[0], ak[1])))
        return super()._track(s)

    def _throttle(self, s, a_cmd):
        """With thrust_proj (engine able to hover): the thrust magnitude is the component of the commanded thrust
        acceleration along the CURRENT thrust axis b = (-sin theta, cos theta), not its norm. The attitude loop needs
        a few tenths of a second to tilt; thrusting with |a_cmd| before the tilt is reached turns a lateral demand
        into vertical thrust (the climbs off the top of the map in the storm). Clipped to the 50 % minimum."""
        if self.thrust_proj is True and self.hover_possible:          # projection on the CURRENT thrust axis
            b = np.array([-np.sin(s[4]), np.cos(s[4])])
            self.sd_main = 0.0
            return float(np.clip(max(float(a_cmd @ b), 0.0) * s[6] / self.p.F, 0.5, 1.0))
        if (self.thrust_vlim is not None and self.hover_possible and np.cos(s[4]) > 0.3
                and s[1] >= self.thrust_vlim_y):
            # milder variant: keep |a_cmd| but never thrust upwards more than thrust_vlim m/s^2 beyond the commanded
            # vertical thrust acceleration, T cos(theta) / m <= a_cmd,y + thrust_vlim (no excess climb while the
            # attitude lags, and unlike the projection no loss of vertical support)
            a = min(float(np.linalg.norm(a_cmd)), (max(float(a_cmd[1]), 0.0) + self.thrust_vlim) / np.cos(s[4]))
            self.sd_main = 0.0
            return float(np.clip(a * s[6] / self.p.F, 0.5, 1.0))
        return super()._throttle(s, a_cmd)

    def _to_action(self, s, a_cmd, engine=True, theta_ff=None, omega_ref=0.0, c_ff=0.0):
        """Commanded thrust acceleration -> (main engine, side engines).
        Wind: cancel the estimated wind; with plan_wind, while tracking a plan, only the forecast error (the planned
        thrust already counters the forecast wind).
        Lateral priority: when the demand is below the engine's 50 % minimum, the engine still pushes with the
        minimum thrust A > |a_cmd|; pointing it along a_cmd would multiply the lateral component by A / |a_cmd|.
        Instead tilt by -asin(a_x / A), which delivers exactly the commanded lateral acceleration a_x."""
        if self.wind_ff:
            w = self.w_hat
            if self.plan_wind and self.phase == "POWERED" and self.plan is not None:
                w -= (known_wind(self.wind, s[1])
                      + self.plan.get("xi0", 0.0) * np.exp(-(self.k_since / 50.0) / self.wind["gust_tau"]))
            a_cmd = a_cmd - np.array([w, 0.0])
        if self.safety and engine and (self.safety == "all" or self.phase == "TERMINAL"):
            a_cmd = self._safe(s, a_cmd)              # a_cmd is the thrust acceleration here (wind already cancelled)
        # ===== BEGIN ADDED (v6): barrier on the map top, saturation-aware allocation =====
        if self.ceil_guard is not None and engine and self.hover_possible and s[3] > 0.0:
            # highest point of the climb with the engine at its minimum (vertical braking |g| - a_min cos theta,
            # 0.3-1.8 m/s^2 when the engine can hover): too high -> free fall, which brakes at |g|
            brake = max(-self.g - self.a_min(s[6]) * np.cos(s[4]), 0.05)
            if s[1] + s[3] ** 2 / (2.0 * brake) > self.y_out - self.ceil_guard:
                engine = False
        if self.alloc == "vprio" and engine and self.hover_possible and theta_ff is None:
            phi = float(np.arctan2(-a_cmd[0], a_cmd[1]))
            if abs(phi) > self.theta_trk:
                # unreachable direction: the clipped tilt, with the thrust that delivers the commanded vertical
                # component a_y (at least the 50 % minimum); the lateral component saturates instead of the vertical
                th = float(np.clip(phi, -self.theta_trk, self.theta_trk))
                T = max(float(a_cmd[1]), 0.0) / np.cos(th)
                throttle = float(np.clip(T * s[6] / self.p.F, 0.5, 1.0))
                self.sd_main = 0.0
                return np.array([main_action(throttle), self._attitude(s, th, omega_ref, c_ff)])
        # ===== END ADDED (v6) =====
        if self.thrust_proj == "target" and engine and self.hover_possible and theta_ff is None:
            # the engine pushes along the body axis, at most theta_trk from the vertical: fly the projection of a_cmd
            # on the achievable thrust direction b(theta_d) (theta_d = the clipped target tilt), (a_cmd . b)^+ b.
            # Equal to |a_cmd| when a_cmd is reachable; when the tracker asks to accelerate downwards or more
            # sideways than the tilt limit allows, |a_cmd| would be full thrust in the wrong direction (the climbs
            # off the top of the map), the projection is the least harmful thrust (clipped to the 50 % minimum).
            th = np.clip(np.arctan2(-a_cmd[0], a_cmd[1]), -self.theta_trk, self.theta_trk)
            b = np.array([-np.sin(th), np.cos(th)])
            throttle = float(np.clip(max(float(a_cmd @ b), 0.0) * s[6] / self.p.F, 0.5, 1.0))
        else:
            throttle = self._throttle(s, a_cmd) if engine else 0.0
        demand = float(np.linalg.norm(a_cmd)) * s[6] / self.p.F
        if theta_ff is not None:
            theta_d = theta_ff
        elif self.lat_priority and engine and self.hover_possible and demand < 0.5 and throttle >= 0.5:
            A = self.p.F * throttle / s[6]
            theta_d = -np.arcsin(np.clip(a_cmd[0] / A, -1.0, 1.0))
        else:
            theta_d = np.arctan2(-a_cmd[0], a_cmd[1])
        theta_d = np.clip(theta_d, -self.theta_trk, self.theta_trk)
        return np.array([main_action(throttle), self._attitude(s, theta_d, omega_ref, c_ff)])


def gate_height(spec, y_gate, margin, zone=2.0, pad=0.3):
    """Raise the gate above any hazard standing within `zone` metres of the pad centre (canyon walls, a rock next
    to the pad): the planned flight then ends above the hazard, and the final metres are the vertical terminal
    descent, which keeps the lander centred over the pad."""
    from lander.geometry import to_pad
    top = -np.inf
    for h in spec["hazards"]:
        P = to_pad(spec, h["poly"])
        near = np.min(np.abs(P[:, 0])) <= zone or (P[:, 0].min() < 0.0 < P[:, 0].max())
        if near:
            top = max(top, float(P[:, 1].max()))
    return max(y_gate, top + R_Y + margin + pad) if np.isfinite(top) else y_gate


def gate_room(spec, zone=2.0):
    """Lateral room of the centre of mass at the pad: distance from the pad centre to the nearest hazard standing within
    `zone` metres of it, minus the half-width R_X of the lander (inf if there is none)."""
    from lander.geometry import to_pad
    room = np.inf
    for h in spec["hazards"]:
        P = to_pad(spec, h["poly"])
        if np.min(np.abs(P[:, 0])) <= zone and not (P[:, 0].min() < 0.0 < P[:, 0].max()):
            room = min(room, float(np.min(np.abs(P[:, 0]))) - R_X)
    return room


def narrow_passage(spec, y_ref=1.4, width=3.8):
    """Hazards rising above y_ref on BOTH sides of the pad, less than `width` apart (a canyon): the good-format
    controller's own test, from the published geometry only."""
    polys, _ = obstacle_polygons(spec)
    n_terrain = sum(b[0] - a[0] > 1e-6 for a, b in zip(spec["terrain"][:-1], spec["terrain"][1:]))
    raised = [P for P in polys[n_terrain:] if P[:, 1].max() > y_ref]
    left = [P[:, 0].max() for P in raised if P[:, 0].max() < 0]
    right = [P[:, 0].min() for P in raised if P[:, 0].min() > 0]
    return bool(left and right and min(right) - max(left) < width)


def use_good_controller(spec):
    """switch="good": the good-format controller (good_controller.py: barrier safety filter, align phase,
    pulsed engine) where it beat this one on held-out seeds 200-279 -- an engine that cannot hover (low gravity),
    heavy gravity (|g| > 11), and a narrow passage beside the pad -- decided from public scenario properties only."""
    light = PARAMS.rho1 / PARAMS.m_dry >= abs(spec["gravity"])
    return light or abs(spec["gravity"]) > 11.0 or narrow_passage(spec)


class TouchdownCutoff:
    """td_cut: keep both engines off from touchdown on (tested, NOT adopted). Both controllers cut the engine only
    while BOTH legs touch: they burn >= 50 % while the lander settles onto its second leg (0.17 s on average on the
    public seeds) and relight whenever a leg's contact flag drops (0.11 s of fuel per landing after first contact).
      mode "first": cut at the first leg contact; "both": cut once both legs touch (never relight).
    The cut only latches with the centre of mass above the pad (|x| <= pad half-width - x_margin).
    Seeds 200-279, paired against switch="good": "first" -19.09 +- 1.39 (143 crashes: at ~0.9 m/s the leg springs
    alone do not stop the body, which bottoms out on the ground -- the burn on one leg is the shock absorber);
    "both" -1.64 +- 0.40 (17 off_pad: a lander that slides a few cm after touchdown can come to rest with one leg's
    contact flag false, which the environment scores off_pad; the relight shuffles it until the flag returns)."""

    def __init__(self, policy, spec, mode="first", x_margin=0.0):
        self.policy, self.mode = policy, mode
        self.half = 0.5 * (spec["pad"][1] - spec["pad"][0]) - x_margin
        self.cut = False

    def reset(self):
        self.cut = False
        return self.policy.reset()

    def act(self, obs, info):
        if not self.cut:
            legs = obs[6] > 0.5, obs[7] > 0.5
            touched = (legs[0] or legs[1]) if self.mode == "first" else (legs[0] and legs[1])
            self.cut = bool(touched and abs(float(info["state"][0])) <= self.half)
        if self.cut:
            return np.array([-1.0, 0.0])
        return self.policy.act(obs, info)

    def __getattr__(self, name):                        # the controller's log, phase, ... for the analysis scripts
        if name == "policy":
            raise AttributeError(name)
        return getattr(self.policy, name)


def make_policy(spec, public_tuned=None):
    cfg = dict(CONFIG, **json.loads(os.environ.get("HAZARD_CFG", "{}")))
    if public_tuned is not None:
        cfg["public_tuned"] = public_tuned
    if cfg["public_tuned"]:                     # the public-seed settings were chosen without the v5 descent MPC
        # (and without the v6 barrier on the map top: with it, public 84.06 -> 82.07, new failures in S09 and S10)
        cfg.update(dict(term_mpc=None, ceil_guard=None), **PUBLIC_TUNED.get(spec.get("sid"), {}))
    elif cfg["scenario_tuned"]:
        cfg.update(SCENARIO_TUNED.get(spec.get("sid"), {}))
    policy = controller(spec, cfg)
    if cfg["td_cut"]:
        policy = TouchdownCutoff(policy, spec, cfg["td_cut"], cfg["td_xmargin"])
    return policy


def controller(spec, cfg):
    if cfg.get("switch") == "always" or (cfg.get("switch") == "good" and use_good_controller(spec)):
        from good_controller import RobustLander, Configuration
        # ===== BEGIN ADDED (report ablations): Configuration overrides on top of the per-scenario settings =====
        good = dict(cfg.get("good_cfg") or {}, **(cfg.get("good_extra") or {}))
        if not cfg.get("hazards", True):
            good["hazards"] = False
        return RobustLander(spec, Configuration(**good)) if good else RobustLander(spec)
        # ===== END ADDED (report ablations) =====
    # ===== BEGIN ADDED (report ablations): no hazard avoidance = a map without rocks and no-fly zones =====
    if not cfg.get("hazards", True):
        spec = dict(spec, hazards=[])
    # ===== END ADDED (report ablations) =====
    can_hover = PARAMS.rho1 / PARAMS.m_dry < abs(spec["gravity"])
    if can_hover:
        gate = dict(y_gate=cfg["y_gate"], v_gate=cfg["v_gate"])
        if cfg["gate_clear"]:
            gate["y_gate"] = gate_height(spec, cfg["y_gate"], cfg["gate_margin"], cfg["gate_zone"], cfg["gate_pad"])
    else:
        gate = {k: cfg[k + "_light"] for k in ("y_gate", "v_gate") if cfg[k + "_light"] is not None}
    windy = any(abs(float(spec["wind"].get(k, 0.0))) > 0 for k in ("mean", "shear", "gust_std"))
    x_tol = cfg["x_tol_haz"]
    if cfg["xtol_allow"] is not None:   # narrow descent between hazards: end the plan closer to the pad centre
        x_tol = float(np.clip(gate_room(spec, cfg["gate_zone"]) - cfg["xtol_allow"], 0.1, x_tol))
    return HazardCascade(spec, margin=cfg["margin"], n_scp=cfg["n_scp"], n_scp_replan=cfg["n_scp_replan"],
                         slack_tol=cfg["slack_tol"], certify_search=cfg["certify_search"],
                         gamma_deg=cfg["gamma_haz"], x_tol=x_tol, term_zone=cfg["term_zone"],
                         plan_wind=cfg["plan_wind"], cone_deg=cfg["cone_deg"], theta_plan_deg=cfg["theta_plan"],
                         lat_priority=cfg["lat_priority"], term_xmax=cfg["term_xmax"],
                         robust=cfg["robust"], dr_eta=cfg["dr_eta"], dr_eps=cfg["dr_eps"],
                         guidance=cfg["guidance"], gcs_kappa=cfg["gcs_kappa"], gcs_iters=cfg["gcs_iters"],
                         cone_vx=cfg["cone_vx"], cone_vx_t=cfg["cone_vx_t"], term_vx=cfg["term_vx"],
                         free_t=cfg["free_t"], thrust_proj=cfg["thrust_proj"], thrust_vlim=cfg["thrust_vlim"],
                         vx_max=cfg["vx_max"], term_kx=cfg["term_kx"], term_vxr=cfg["term_vxr"],
                         term_off=cfg["term_off"], coast=cfg["coast"], coast_hi=cfg["coast_hi"],
                         coast_clear=cfg["coast_clear"], coast_final=cfg["coast_final"], coast_room=cfg["coast_room"],
                         gust_kf=cfg["gust_kf"], safety=cfg["safety"], safety_clear=cfg["safety_clear"],
                         safety_omega=cfg["safety_omega"], thrust_vlim_y=cfg["thrust_vlim_y"],
                         alloc=cfg["alloc"], ceil_guard=cfg["ceil_guard"], ceil_plan=cfg["ceil_plan"],   # v6
                         thrust_smooth=cfg["thrust_smooth"], smooth_cone=cfg["smooth_cone"],             # v7
                         replan_drift=cfg["replan_drift"], replan_wind=cfg["replan_wind"],               # v8
                         replan_min=cfg["replan_min"],
                         term_mpc=cfg["term_mpc"] if (cfg["term_mpc_gust"] is None or
                                                      float(spec["wind"]["gust_std"]) >= cfg["term_mpc_gust"]) else None,
                         allow_off=cfg["allow_off"], wind_ff=cfg["wind_ff"] and windy, term_brake=cfg["term_brake"],
                         v_td=cfg["v_td"], brake_margin=cfg["brake_margin"], tgo_margin=cfg["tgo_margin"],
                         derate=cfg["derate"], replan_every=cfg["replan_every"], **gate)
