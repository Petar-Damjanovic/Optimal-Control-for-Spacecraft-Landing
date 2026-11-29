"""Convex control-barrier-function safety filter on the commanded thrust acceleration (Question 5.2).

Ported from the team's good-format controller (lander/challenge.py, SafetyFilter and _safe_action). For every
inflated obstacle j, with q_j its point closest to the lander's centre of mass p, n_j the unit normal from it towards
p and h_j = n_j . (p - q_j) the clearance, the filter enforces the relative-degree-two barrier condition
    h_j'' + 2 w h_j' + w^2 h_j >= delta_j,    h_j' = n_j . v,   h_j'' = n_j . (u + [wind, g]),
i.e. the LINEAR constraint  n_j . u >= -2 w n_j . v - w^2 h_j - n_j . [wind, g] + delta_j  on the thrust acceleration u
(normals frozen at the measured state), with a gust-sized margin delta_j. It returns the u closest to the desired
command subject to these constraints, the thrust bound, the tilt cone and a cone of 15 deg around the current body
axis (the attitude loop cannot turn the thrust faster); soft slacks keep it feasible. A small convex QP per step.
"""
import numpy as np
import cvxpy as cp

from hazard_geometry import closest_points


class SafetyFilter:
    def __init__(self, count, tilt_deg=35.0, cone_deg=15.0):
        self.H = cp.Parameter((count, 2))
        self.rhs = cp.Parameter(count)
        self.target = cp.Parameter(2)
        self.cap = cp.Parameter(nonneg=True)
        self.direction = cp.Parameter(2, value=np.array([0.0, 1.0]))
        self.u = cp.Variable(2)
        slack = cp.Variable(count, nonneg=True)
        self.problem = cp.Problem(cp.Minimize(cp.sum_squares(self.u - self.target) + 1e4 * cp.sum(slack)),
                                  [self.H @ self.u >= self.rhs - slack, cp.norm(self.u) <= self.cap,
                                   self.u[1] >= np.cos(np.radians(tilt_deg)) * cp.norm(self.u),
                                   self.direction @ self.u >= np.cos(np.radians(cone_deg)) * cp.norm(self.u)])
        assert self.problem.is_dcp(dpp=True)

    def solve(self, target, H, rhs, cap, direction):
        self.H.value, self.rhs.value = H, rhs
        self.target.value, self.cap.value, self.direction.value = target, cap, direction
        try:
            self.problem.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            return np.asarray(target, float)
        if self.problem.status not in ("optimal", "optimal_inaccurate") or self.u.value is None:
            return np.asarray(target, float)
        return np.asarray(self.u.value, float).copy()


def barrier_rows(s, obstacles, skip, wind, g, delta_x, delta_y, omega=3.0, limits=None):
    """Rows (H, rhs) of the barrier constraints H u >= rhs at state s (pad frame); `skip[j]` drops obstacle j
    (the terrain under the pad while landing). `limits` = (x_lo, x_hi) adds the map's side walls."""
    n_rows = len(obstacles) + (2 if limits is not None else 0)
    H, rhs = np.zeros((n_rows, 2)), np.full(n_rows, -1e3)
    acc = np.array([wind, g])
    for j, O in enumerate(obstacles):
        if skip[j]:
            continue
        q, _, n = closest_points(O, s[None, :2])
        q, n = q[0], n[0]
        h = float(n @ (s[:2] - q))
        H[j] = n
        rhs[j] = -2 * omega * float(n @ s[2:4]) - omega ** 2 * h - float(n @ acc) + abs(n[0]) * delta_x + abs(n[1]) * delta_y
    if limits is not None:
        for i, (n, bound) in enumerate(((np.array([1.0, 0.0]), limits[0]), (np.array([-1.0, 0.0]), -limits[1]))):
            j = len(obstacles) + i
            H[j] = n
            rhs[j] = -2 * omega * float(n @ s[2:4]) - omega ** 2 * (float(n @ s[:2]) - bound) - float(n @ acc)
    return H, rhs
