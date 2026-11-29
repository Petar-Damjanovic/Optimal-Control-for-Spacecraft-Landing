# Copied unchanged from the team's good_format_submission.zip (lander/challenge.py); only its relative imports
# (from .x) were made absolute (from lander.x), so that it runs on top of this submission's lander package.
"""Wind-aware SOCP guidance, geometric corridors and a convex safety filter.

The policy reads only observations, the public specification, info['state'] and
info['t']. Q3/Q4 code and the supplied physics/evaluator are not changed.
"""
import heapq
from dataclasses import dataclass

import cvxpy as cp
import numpy as np
from scipy.spatial import ConvexHull

from lander.controllers import CascadeController
from lander.geometry import closest_point_convex, obstacle_polygons
from lander.lcvx import LanderSOCP
from lander.params import LEG_DOWN, P, R_X, R_Y
from lander.wind import GustEstimator, known_wind


def inflate_polygon(poly, halfsize):
    """Exact convex Minkowski sum with an axis-aligned footprint box."""
    corners = np.array([[-1., -1.], [-1., 1.], [1., -1.], [1., 1.]]) * halfsize
    points = (poly[:, None, :] + corners[None, :, :]).reshape(-1, 2)
    return points[ConvexHull(points).vertices]


def separating_points(poly, points):
    """Vectorized closest boundary points and outward separating normals."""
    edges = np.roll(poly, -1, axis=0) - poly
    normals = np.column_stack([edges[:, 1], -edges[:, 0]]) / np.linalg.norm(edges, axis=1)[:, None]
    relative = points[:, None, :] - poly[None, :, :]
    signed = np.einsum("nej,ej->ne", relative, normals)
    inside = np.all(signed <= 0, axis=1)
    along = np.clip(np.einsum("nej,ej->ne", relative, edges) / np.sum(edges**2, axis=1), 0, 1)
    projections = poly[None, :, :] + along[:, :, None] * edges[None, :, :]
    squared = np.sum((points[:, None, :] - projections)**2, axis=2)
    nearest = np.argmin(squared, axis=1)
    indices = np.arange(len(points))
    q = projections[indices, nearest].copy()
    distance = np.linalg.norm(points - q, axis=1)
    normal = (points - q) / np.maximum(distance[:, None], 1e-9)
    face = np.argmax(signed, axis=1)
    use_face = inside | (distance < 1e-9)
    normal[use_face] = normals[face[use_face]]
    q[use_face] = points[use_face] - signed[indices[use_face], face[use_face], None] * normal[use_face]
    return q, normal


@dataclass(frozen=True)
class Configuration:
    hazards: bool = True
    robust: bool = True
    wind: bool = True
    N: int = 30
    replan_steps: int = 10
    clearance: float = 0.10
    gust_multiplier: float = 1.65
    attitude_delay: float = 0.15
    scp_iterations: int = 3


class CorridorRoute:
    """Visibility graph around conservative, footprint-inflated rectangles."""

    def __init__(self, polygons, goal, padding, limits):
        self.lo = np.array([p.min(axis=0) - padding for p in polygons])
        self.hi = np.array([p.max(axis=0) + padding for p in polygons])
        self.limits = limits
        vertices = [np.asarray(goal, float)]
        for low, high in zip(self.lo, self.hi):
            for x in (low[0] - 0.035, high[0] + 0.035):
                for y in (low[1] - 0.035, high[1] + 0.035):
                    point = np.array([x, y])
                    if self.point_clear(point):
                        vertices.append(point)
        self.vertices = np.array(vertices)
        self.edges = [[] for _ in vertices]
        for i in range(len(vertices)):
            for j in range(i):
                if self.segment_clear(vertices[i], vertices[j]):
                    distance = float(np.linalg.norm(vertices[i] - vertices[j]))
                    self.edges[i].append((j, distance))
                    self.edges[j].append((i, distance))

    def point_clear(self, p):
        xmin, xmax, ymax = self.limits
        return (xmin <= p[0] <= xmax and p[1] <= ymax
                and not np.any(np.all((p > self.lo) & (p < self.hi), axis=1)))

    def segment_clear(self, a, b):
        d = np.asarray(b) - a
        near, far = np.full(len(self.lo), -np.inf), np.full(len(self.lo), np.inf)
        for axis in (0, 1):
            if abs(d[axis]) < 1e-10:
                outside = (a[axis] <= self.lo[:, axis]) | (a[axis] >= self.hi[:, axis])
                near[outside], far[outside] = np.inf, -np.inf
            else:
                t1, t2 = (self.lo[:, axis] - a[axis]) / d[axis], (self.hi[:, axis] - a[axis]) / d[axis]
                near = np.maximum(near, np.minimum(t1, t2))
                far = np.minimum(far, np.maximum(t1, t2))
        return not np.any((np.maximum(near, 0) < np.minimum(far, 1) - 1e-9))

    def path(self, start):
        if self.segment_clear(start, self.vertices[0]):
            return np.array([start, self.vertices[0]])
        distances, previous, queue = {}, {}, []
        for j, point in enumerate(self.vertices):
            if self.segment_clear(start, point):
                value = float(np.linalg.norm(point - start))
                distances[j], previous[j] = value, None
                heapq.heappush(queue, (value, j))
        while queue:
            distance, i = heapq.heappop(queue)
            if distance != distances[i]:
                continue
            if i == 0:
                route = []
                while i is not None:
                    route.append(self.vertices[i])
                    i = previous[i]
                return np.vstack([start, *route[::-1]])
            for j, length in self.edges[i]:
                value = distance + length
                if value < distances.get(j, np.inf):
                    distances[j], previous[j] = value, i
                    heapq.heappush(queue, (value, j))
        # A recovery seed; subsequent SOCP constraints still decide feasibility.
        roof = min(self.limits[2] - 0.1, max(float(start[1]), float(self.hi[:, 1].max()) + 0.1))
        return np.array([start, [start[0], roof], [self.vertices[0, 0], roof], self.vertices[0]])


class SafetyFilter:
    """Relative-degree-two barrier inequalities in thrust acceleration.

Normals are fixed at the measured state before each convex solve. Soft slacks
handle states from which the selected local constraints cannot all be met.
This is a safety correction, not a guarantee for the nonlinear stochastic body.
"""

    def __init__(self, count, tilt=35):
        self.H = cp.Parameter((count, 2))
        self.rhs = cp.Parameter(count)
        self.target = cp.Parameter(2)
        self.cap = cp.Parameter(nonneg=True)
        self.direction = cp.Parameter(2, value=np.array([0., 1.]))
        self.u = cp.Variable(2)
        slack = cp.Variable(count, nonneg=True)
        self.problem = cp.Problem(cp.Minimize(cp.sum_squares(self.u - self.target) + 1e4 * cp.sum(slack)),
            [self.H @ self.u >= self.rhs - slack, cp.norm(self.u) <= self.cap,
             self.u[1] >= np.cos(np.radians(tilt)) * cp.norm(self.u),
             self.direction @ self.u >= np.cos(np.radians(15)) * cp.norm(self.u)])
        assert self.problem.is_dcp(dpp=True)

    def solve(self, target, H, rhs, cap, direction):
        self.H.value, self.rhs.value = H, rhs
        self.target.value, self.cap.value = target, cap
        self.direction.value = direction
        try:
            self.problem.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            return target
        if self.problem.status not in ("optimal", "optimal_inaccurate"):
            return target
        return np.asarray(self.u.value).copy()


class RobustLander(CascadeController):
    """The same geometry- and state-dependent controller for every scenario."""

    def __init__(self, spec, config=None):
        self.spec = spec
        self.config = config or Configuration()
        self.gust = GustEstimator(spec, enabled=self.config.wind)
        light = abs(spec["gravity"]) < P.rho1 / P.m_dry
        y_gate, v_gate = (1.8, 0.8) if light else (1.4, 1.3)
        super().__init__(gravity=spec["gravity"], spec=spec, N=self.config.N,
                         replan_every=self.config.replan_steps, gamma_deg=0,
                         theta_plan_deg=30, theta_trk_deg=35,
                         y_gate=y_gate, v_gate=v_gate, x_tol=0.18)
        polygons, kinds = obstacle_polygons(spec)
        terrain_count = sum(b[0] - a[0] > 1e-6 for a, b in zip(spec["terrain"][:-1], spec["terrain"][1:]))
        self.polygons = polygons if self.config.hazards else polygons[:terrain_count]
        self.is_terrain = np.arange(len(self.polygons)) < terrain_count
        # A tight passage leaves little room for attitude and tracking error.
        # Determine its width from the published geometry, without map IDs.
        raised = [p for p in self.polygons[terrain_count:] if p[:, 1].max() > y_gate]
        left = [p[:, 0].max() for p in raised if p[:, 0].max() < 0]
        right = [p[:, 0].min() for p in raised if p[:, 0].min() > 0]
        narrow = bool(left and right and min(right) - max(left) < 3.8)
        self.gust_factor = max(self.config.gust_multiplier, 3.0) if narrow else self.config.gust_multiplier
        self.model_error = np.array([0.7, 0.8] if narrow else [0.35, 0.4])
        self.inflated = [inflate_polygon(p, np.array([R_X, R_Y]) + self._padding()) for p in self.polygons]
        c = 0.5 * (spec["pad"][0] + spec["pad"][1])
        ymax = 400 / 30 - 0.25 - (spec["pad"][2] + LEG_DOWN)
        self.limits = (1.0 - c, 19.0 - c, ymax)
        self.G = LanderSOCP(P, self.N, self.g, terminal="gate", gamma_deg=15,
                           theta_max_deg=25, thrust_frac=0.90, y_gate=y_gate, v_gate=v_gate,
                           x_tol=0.18, shear=spec["wind"]["shear"] if self.config.wind else 0,
                           n_obs=len(self.polygons), trust_region=True, w_slack=1e4,
                           map_limits=((self.limits[0], self.limits[1]), ymax))
        # Smooth thrust changes so the point-mass reference does not demand
        # instantaneous attitude reversals from the rigid body.
        self.initial_u = cp.Parameter(2, value=np.zeros(2))
        self.initial_direction = cp.Parameter(2, value=np.array([0., 1.]))
        self.horizontal_step = cp.Parameter(nonneg=True, value=1.)
        objective = (self.G.fuel_expr + 1e4 * self.G.slack
                     + 0.12 * cp.sum_squares(self.G.u[1:] - self.G.u[:-1])
                     + 0.08 * cp.sum_squares(self.G.u[0] - self.initial_u))
        constraints = list(self.G.prob.constraints) + [
            cp.abs(self.G.u[1:, 0] - self.G.u[:-1, 0]) <= self.horizontal_step,
            self.initial_direction @ self.G.u[0] >= np.cos(np.radians(12)) * cp.norm(self.G.u[0])]
        self.G.prob = cp.Problem(cp.Minimize(objective), constraints)
        assert self.G.prob.is_dcp(dpp=True)
        pad = np.array([R_X, R_Y]) + self._padding() + [0.08, 0.08]
        self.router = CorridorRoute(self.polygons, [0, y_gate], pad, self.limits)
        self.filter = SafetyFilter(len(self.polygons) + 2)
        self.reset()

    def reset(self):
        super().reset()
        self.gust.reset()
        self.a_prev = np.zeros(2)
        self.xi, self.now = 0.0, 0.0
        self.x_integral = 0.0
        self.log["plans"] = []
        self.log["plan_rejections"] = 0

    def _padding(self):
        extra = np.zeros(2)
        if self.config.robust:
            reaction = self.config.replan_steps / 50 + self.config.attitude_delay
            # If the residual acceleration is bounded by d over the reaction
            # interval, its position error is bounded by d * reaction^2 / 2.
            # The one-sided 95% stationary-Gaussian gust quantile is a local
            # design envelope, not a whole-episode collision guarantee.
            extra = 0.5 * reaction**2 * np.array([
                self.gust_factor * self.spec["wind"]["gust_std"] + self.model_error[0],
                self.model_error[1]])
        return np.full(2, self.config.clearance) + extra

    def _wind(self, y, future=0.0):
        if not self.config.wind:
            return np.zeros_like(np.asarray(y, dtype=float))
        return known_wind(self.spec["wind"], y) + self.xi * np.exp(-np.asarray(future) / self.gust.gust_tau)

    def _seed(self, state):
        path = self.router.path(state[:2])
        length = np.r_[0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        if length[-1] < 1e-6:
            return np.tile(path[-1], (self.N + 1, 1)), 3.0
        samples = np.linspace(0, length[-1], self.N + 1)
        reference = np.column_stack([np.interp(samples, length, path[:, i]) for i in (0, 1)])
        return reference, float(np.clip(length[-1] / 2.4 + 1.3, 3.0, 10.5))

    def _halfspaces(self, reference, dt):
        spaces = []
        max_u = P.F / P.m_dry
        max_w = abs(self.spec["wind"]["mean"]) + 2.0 + 3 * self.spec["wind"]["gust_std"]
        for poly in self.inflated:
            q, H = separating_points(poly, reference)
            # Bound the inward bow of a held-acceleration arc relative to its
            # endpoint chord by max(n'a, 0) * dt^2 / 8.
            nacc = abs(H[:, 0]) * (0.5 * max_u + max_w) + H[:, 1] * self.g + np.maximum(H[:, 1], 0) * max_u
            curvature = np.maximum(0, nacc) * dt**2 / 8
            b = np.sum(H * q, axis=1) + curvature
            spaces.append((H, b))
        return spaces

    def _candidate(self, state, tgo, reference, iterations=None):
        if tgo <= 0.5 or tgo >= 15 or state[6] <= P.m_dry + 1e-4:
            return None
        best = None
        throttle = 0.0 if self.a_prev[0] <= 0 else (self.a_prev[0] + 1) / 2
        self.initial_u.value = P.F * throttle / state[6] * np.array([-np.sin(state[4]), np.cos(state[4])])
        self.initial_direction.value = [-np.sin(state[4]), np.cos(state[4])]
        self.horizontal_step.value = 7.0 * tgo / self.N
        for _ in range(iterations or self.config.scp_iterations):
            times = np.arange(self.N) * tgo / self.N
            drift = (self.spec["wind"]["mean"] + self.spec["wind"]["shear"] * LEG_DOWN / 10
                     + self.xi * np.exp(-times / self.gust.gust_tau)) if self.config.wind else np.zeros(self.N)
            spaces = self._halfspaces(reference, tgo / self.N)
            try:
                sol = self.G.solve(state[:4], tgo, state[6], wind=drift,
                                   halfspaces=spaces, pbar=reference, delta=2.5,
                                   allow_off=True)
            except (ValueError, cp.error.ParameterError):
                return None
            self.log["n_solves"] += 1
            if sol is None:
                return best
            shift = np.max(np.linalg.norm(sol.p - reference, axis=1))
            reference = sol.p.copy()
            if sol.slack < 0.006:
                wind = self._wind(sol.p[:-1, 1], times)
                best = dict(kind="q5", tgo=tgo, dt=tgo / self.N, p=sol.p, v=sol.v,
                            a=sol.u, m=sol.m, sol=sol, wind=wind)
                if shift < 0.08:
                    break
        if best is None:
            self.log["plan_rejections"] += 1
        return best

    def _search(self, s, refine=6):
        reference, base = self._seed(s)
        best = None
        for tgo in np.unique(np.clip(base * np.array([0.85, 1.0, 1.2]), 2.5, 12.0)):
            plan = self._candidate(s, float(tgo), reference)
            if plan is not None and (best is None or plan["sol"].fuel < best["sol"].fuel):
                best = plan
        if best is not None:
            margin = self._candidate(s, min(14.0, 1.1 * best["tgo"]), best["p"])
            if margin is not None:
                best = margin
        return best

    def _replan(self, s):
        if self.plan is not None:
            elapsed = self.k_since / 50
            remaining = self.plan["tgo"] - elapsed
            if remaining > 0.75:
                for factor in (1.0, 1.15):
                    tgo = factor * remaining
                    samples = elapsed + np.arange(self.N + 1) * tgo / self.N
                    old_times = np.arange(self.N + 1) * self.plan["dt"]
                    ref = np.column_stack([np.interp(samples, old_times, self.plan["p"][:, i]) for i in (0, 1)])
                    ref[0] = s[:2]
                    plan = self._candidate(s, tgo, ref, iterations=2)
                    if plan is not None:
                        return plan
        return self._search(s)

    def _reference(self, s):
        p = self.plan
        t = min(self.k_since / 50, p["tgo"])
        i = min(int(t / p["dt"]), self.N - 1)
        tau = min(t - i * p["dt"], p["dt"])
        thrust = p["a"][i]
        acc = thrust + [p["wind"][i], self.g]
        return i, p["p"][i] + tau * p["v"][i] + 0.5 * tau**2 * acc, p["v"][i] + tau * acc, thrust

    def _track(self, s):
        i, pref, vref, thrust = self._reference(s)
        command = thrust + self.kp_trk * (pref - s[:2]) + self.kd_trk * (vref - s[2:4])
        command[0] -= float(self._wind(s[1])) - self.plan["wind"][i]
        self.log["track_err"].append(float(np.linalg.norm(pref - s[:2])))
        return self._safe_action(s, command)

    def _landing_room(self, s):
        width = self.spec["pad"][1] - self.spec["pad"][0]
        left, right = -width / 2 + 0.30, width / 2 - 0.30
        # Switch while there is still height to align and brake, but only in a
        # footprint-clear vertical landing corridor. Avoid endlessly replanning
        # toward an approach gate just above the actual state.
        padding = np.array([R_X, R_Y]) + self._padding()
        for is_terrain, poly in zip(self.is_terrain, self.polygons):
            if is_terrain:
                continue
            low, high = poly.min(axis=0) - padding, poly.max(axis=0) + padding
            if high[1] < 0 or low[1] > s[1]:
                continue
            if s[0] < low[0]:
                right = min(right, low[0])
            elif s[0] > high[0]:
                left = max(left, high[0])
            else:
                return -1.0
        room = min(s[0] - left, right - s[0])
        return room

    def _go_terminal(self, s):
        room = self._landing_room(s)
        speed = min(0.8, max(0.25, room / 0.6))
        return room > 0.04 and s[1] < self.y_gate + 0.9 and abs(s[2]) < speed and abs(s[4]) < 0.3

    def _align(self, s):
        room = self._landing_room(s)
        predictive_room = room - 0.35 * abs(s[2])
        ready = room > 0.08 and predictive_room > 0.03 and abs(s[4]) < 0.35
        target = np.array([0., self.y_gate]) if room > 0 else self.router.path(s[:2])[1]
        centre_at_height = np.array([0., s[1]])
        if self.router.point_clear(centre_at_height) and self.router.segment_clear(s[:2], centre_at_height):
            target = np.array([0., self.y_gate])
        scale = float(np.clip(predictive_room / 0.25, 0.25, 1.0))
        vy = (-min(2.5, max(self.v_gate, np.sqrt(4.0 * max(s[1] - self.y_gate - 0.4, 0)))) * scale
              if ready else float(np.clip(0.8 * (target[1] - s[1]), 0, 1.0)))
        self.x_integral = float(np.clip(self.x_integral + 0.02 * s[0], -1.5, 1.5))
        command = np.array([-float(self._wind(s[1])) + 1.2 * (target[0] - s[0])
                            - 3.0 * s[2] - 0.25 * self.x_integral,
                            -self.g + 3.0 * (vy - s[3])])
        return self._safe_action(s, command)

    def _terminal(self, s):
        turbulence = self.spec["wind"]["torque_std"] > 0
        speed_extra = 0.0 if turbulence else 0.3
        vy = -min(self.v_gate + speed_extra,
                  max(0.6 + speed_extra, (1.5 + speed_extra) * max(s[1], 0)))
        self.x_integral = float(np.clip(self.x_integral + 0.02 * s[0], -1.5, 1.5))
        command = np.array([-float(self._wind(s[1])) - 1.2 * s[0] - 3.0 * s[2]
                            - 0.25 * self.x_integral,
                            -self.g + 3.0 * (vy - s[3])])
        return self._safe_action(s, command)

    def _fallback(self, s):
        path = self.router.path(s[:2])
        target = path[1]
        velocity = np.clip(0.8 * (target - s[:2]), [-1.8, -1.0], [1.8, 1.0])
        command = np.array([-float(self._wind(s[1])), -self.g]) + [2.0, 2.5] * (velocity - s[2:4])
        return self._safe_action(s, command)

    def _safe_action(self, s, desired):
        H = np.zeros((len(self.polygons) + 2, 2))
        rhs = np.full(len(H), -1000.0)
        wind = float(self._wind(s[1]))
        omega = 3.0
        for j, poly in enumerate(self.inflated):
            if self.is_terrain[j] and self.phase == "TERMINAL":
                continue
            q, _, normal = closest_point_convex(poly, s[:2])
            h = normal @ (s[:2] - q)
            H[j] = normal
            disturbance = (abs(normal[0]) * (self.gust_factor * self.spec["wind"]["gust_std"] + self.model_error[0])
                           + abs(normal[1]) * self.model_error[1]) if self.config.robust else 0
            rhs[j] = -2 * omega * (normal @ s[2:4]) - omega**2 * h - normal @ [wind, self.g] + disturbance
        for j, (normal, bound) in enumerate(((np.array([1., 0.]), self.limits[0]),
                                            (np.array([-1., 0.]), -self.limits[1])), len(self.polygons)):
            H[j] = normal
            h = normal @ s[:2] - bound
            rhs[j] = -2 * omega * (normal @ s[2:4]) - omega**2 * h - normal @ [wind, self.g]
        safe = self.filter.solve(desired, H, rhs, 0.99 * P.F / s[6],
                                 np.array([-np.sin(s[4]), np.cos(s[4])]))
        return self._to_action(s, safe)

    def _throttle(self, s, command):
        # The real engine can switch off in every Q5 condition. Pulsing realizes
        # the convex-hull planner's subminimum average demands in all gravities.
        demand = float(np.linalg.norm(command) * s[6] / P.F)
        if demand >= 0.5:
            self.sd_main = 0.0
            return float(np.clip(demand, 0.5, 1.0))
        demand = max(0.0, float(command @ [-np.sin(s[4]), np.cos(s[4])])) * s[6] / P.F
        self.sd_main += demand
        if self.sd_main >= 0.5:
            self.sd_main -= 0.5
            return 0.5
        return 0.0

    def act(self, obs, info):
        # Access only the two allowed info fields. Do not inspect outcome, fuel,
        # seeds, simulator objects or private environment attributes.
        s = np.asarray(info["state"], float)
        self.now = float(info["t"])
        self.xi = float(np.clip(self.gust.update(s, self.a_prev), -5, 5)) if self.config.wind else 0.0
        if self.hover_possible is None:
            self.hover_possible = self.a_min(P.m_dry) < -self.g
            self.phase = "POWERED"
        legs = obs[6] > 0.5, obs[7] > 0.5
        if legs[0] and legs[1]:
            self.phase = "TOUCHDOWN"
            action = np.array([-1.0, 0.0])
        else:
            if self.phase == "TOUCHDOWN":
                self.phase = "TERMINAL"
            if (self.phase == "TERMINAL" and s[1] > 1.0
                    and (self._landing_room(s) < -0.1 or abs(s[2]) > 1.8)):
                # A strong gust can carry the body out of the final corridor.
                # Reacquire it at altitude instead of remaining in terminal
                # descent indefinitely while burning the remaining fuel.
                self.phase = "ALIGN"
            if self.phase != "TERMINAL" and self._go_terminal(s):
                self.phase = "TERMINAL"
            elif self.phase == "POWERED" and abs(s[0]) < 2.0:
                self.phase = "ALIGN"
            old = self.plan
            action = self._align(s) if self.phase == "ALIGN" else self._step(s)
            if self.plan is not None and self.plan is not old:
                self.log["plans"].append(dict(t=self.now, tgo=self.plan["tgo"],
                                              p=self.plan["p"].copy(), v=self.plan["v"].copy(),
                                              u=self.plan["a"].copy(), slack=self.plan["sol"].slack))
        self.a_prev = np.asarray(action).copy()
        self.k += 1
        self.k_since += 1
        return self.a_prev.copy()


def make_no_robust(spec):
    """Q5.3 ablation: retain footprint geometry, remove uncertainty tightening."""
    return RobustLander(spec, Configuration(robust=False))


def make_no_hazards(spec):
    """Q5.3 ablation: retain terrain, omit rocks and no-fly-zone avoidance."""
    return RobustLander(spec, Configuration(hazards=False))

