"""Stochastic tube MPC for the lateral axis of the final descent (Question 5, version 5).

Why. In the submitted cascade the SOCP guidance ends at a gate above the pad and a fixed descent law flies the last
1-3 s: braking profile vertically, a weak PD towards the pad centre laterally. That law does not know where the
hazards and the map edges are, nor where the gust is going, and it is where the remaining failures happen (lateral
drift into a crater rim, a boulder or off the map edge in S02, S03, S10).

What. Every control step (50 Hz) a small convex QP plans the lateral motion over the rest of the descent:
  * Exact convexification of the hazards. The vertical motion follows the braking law, so it is predicted
    (vertical_profile) and the height y_k of every node is known before the solve. For a known height the
    nonconvex "box outside every convex polygon" constraint becomes ONE interval per node: the slab of the
    lander's box at height y_k meets each polygon in an x-range, and the free interval that contains the pad
    centre is x_lo(y_k) <= x_k <= x_hi(y_k) (slab_intervals). No relaxation, no binaries: the side of every
    hazard is fixed by the pad (the lander lands between its neighbours).
  * Disturbance prediction. The gust is an Ornstein-Uhlenbeck process: given the current estimate xi_hat,
    its conditional mean is xi_hat exp(-t / tau) and the known wind (mean + shear at the predicted height) is added
    node by node -- the plan anticipates where the wind will push.
  * Probabilistic reachable sets (Hewing & Zeilinger 2018; tube MPC, Mayne et al. 2005). What the forecast cannot
    know -- the OU innovation, the error of the current estimate, the engine's random dispersion -- drives the
    error between the plan and the real lander. Its covariance under the closed loop (approximated by a PD loop
    with the attitude lag) is propagated from zero at the current node; every corridor bound is tightened by
    kappa * sigma_x(t_k), so that Pr[the lander stays in the interval] >= 1 - eps per node (kappa = Phi^-1(1 - eps)).
  * Attitude lag. The lateral thrust acceleration follows the command through a first-order lag tau_a (the
    lander has to rotate first); the actual lateral acceleration now is the third state.
The tightened interval constraints are soft (exact-penalty slacks), so the QP is always feasible; with no room
left it keeps the lander as central as it can.
"""
import numpy as np
import cvxpy as cp
from scipy.linalg import expm

from lander.params import P as PARAMS, R_X, LEG_DOWN
from lander.geometry import obstacle_polygons
from lander.scenarios import W as MAP_W


def clip_slab(poly, y_lo, y_hi):
    """x-range of the convex polygon inside the horizontal slab y_lo <= y <= y_hi (None if they do not meet)."""
    pts = np.asarray(poly, float)
    for bound, keep in ((y_lo, lambda y: y >= y_lo), (y_hi, lambda y: y <= y_hi)):
        out = []
        n = len(pts)
        for i in range(n):
            a, b = pts[i], pts[(i + 1) % n]
            ka, kb = keep(a[1]), keep(b[1])
            if ka:
                out.append(a)
            if ka != kb and abs(b[1] - a[1]) > 1e-12:
                t = (bound - a[1]) / (b[1] - a[1])
                out.append(a + t * (b - a))
        if not out:
            return None
        pts = np.array(out)
    return float(pts[:, 0].min()), float(pts[:, 0].max())


def slab_intervals(spec, y_grid, rx=R_X, below=LEG_DOWN + 0.05, above=0.65, edge=0.3):
    """Free interval [x_lo, x_hi] of the lander's centre at each height of y_grid (pad frame): the box
    [x - rx, x + rx] x [y - below, y + above] must miss every hazard and every terrain piece that rises above the pad,
    and the centre must stay `edge` inside the map. The interval is the one that contains the pad centre x = 0."""
    polys, _ = obstacle_polygons(spec)
    c = 0.5 * (spec["pad"][0] + spec["pad"][1])
    pad_top = -LEG_DOWN + 0.05                       # the pad surface is at y = -LEG_DOWN in the pad frame
    polys = [P for P in polys if P[:, 1].max() > pad_top]
    lo = np.full(len(y_grid), -c + edge)
    hi = np.full(len(y_grid), MAP_W - c - edge)
    for i, y in enumerate(y_grid):
        for P in polys:
            r = clip_slab(P, y - below, y + above)
            if r is None:
                continue
            a, b = r[0] - rx, r[1] + rx
            if b <= 0.0:
                lo[i] = max(lo[i], b)
            elif a >= 0.0:
                hi[i] = min(hi[i], a)
            else:                                    # the pad column itself is blocked at this height: no constraint
                pass
    return lo, hi


def vertical_profile(y, vy, g, a_min, a_max, a_b, v_td, v_gate=None, h=0.02, t_max=6.0):
    """Predicted height and vertical thrust acceleration under the terminal descent law (braking profile
    v_y = -sqrt(v_td^2 + 2 a_b y) followed with gain 3, or the constant gate speed if v_gate is given)."""
    ts, ys, aths = [0.0], [y], []
    t = 0.0
    while y > 0.0 and t < t_max:
        v_ref = -v_gate if v_gate is not None else -np.sqrt(v_td ** 2 + 2.0 * a_b * max(y, 0.0))
        a_th = float(np.clip(-g + (0.0 if v_gate is not None else a_b) + 3.0 * (v_ref - vy), a_min, a_max))
        vy += (a_th + g) * h
        y += vy * h
        t += h
        ts.append(t)
        ys.append(y)
        aths.append(a_th)
    aths.append(aths[-1] if aths else -g)
    return np.array(ts), np.array(ys), np.array(aths)


def prs_sigma(sig_g, tau_g, sig_e, tau_a=0.2, kp=4.0, kd=3.0, q_disp=0.06, h=0.02, t_max=6.0):
    """Standard deviation of the lateral position error x - x_plan over time (probabilistic reachable set).
    State [e_x, e_v, e_a, xi_err]: e_a follows the feedback u = -kp e_x - kd e_v through the attitude lag tau_a;
    xi_err is the OU gust error (initial variance sig_e^2 = error of the current estimate, stationary sig_g^2);
    q_disp is the spectral density of the engine's random dispersion (white lateral acceleration)."""
    A = np.array([[0.0, 1.0, 0.0, 0.0],
                  [0.0, 0.0, 1.0, 1.0],
                  [-kp / tau_a, -kd / tau_a, -1.0 / tau_a, 0.0],
                  [0.0, 0.0, 0.0, -1.0 / max(tau_g, 1e-3)]])
    Qc = np.diag([0.0, q_disp, 0.0, 2.0 * sig_g ** 2 / max(tau_g, 1e-3)])
    # exact discretization of the covariance (Van Loan)
    n = 4
    M = np.zeros((2 * n, 2 * n))
    M[:n, :n], M[:n, n:], M[n:, n:] = -A, Qc, A.T
    E = expm(M * h)
    Ad = E[n:, n:].T
    Qd = Ad @ E[:n, n:]
    S = np.diag([0.0, 0.0, 0.0, sig_e ** 2])
    steps = int(round(t_max / h))
    out = np.empty(steps + 1)
    out[0] = 0.0
    for k in range(1, steps + 1):
        S = Ad @ S @ Ad.T + Qd
        out[k] = np.sqrt(max(S[0, 0], 0.0))
    return np.arange(steps + 1) * h, out


class LateralMPC:
    """x_{k+1} = x_k + dt v_k + dt^2/2 (a_k + w_k),  v_{k+1} = v_k + dt (a_k + w_k),
       a_{k+1} = beta a_k + (1 - beta) u_k  (beta = exp(-dt / tau_a): attitude lag),
    w_k = predicted wind; tightened soft interval constraints; quadratic cost towards the pad centre."""

    def __init__(self, spec, N=15, tau_a=0.2, kappa=1.645, theta_max_deg=30.0, q_x=1.0, q_v=0.5, r_u=0.02,
                 r_du=0.05, q_xN=20.0, q_vN=20.0, rho=200.0, pad_margin=0.35, dt_min=0.04, dt_max=0.2):
        self.spec, self.N, self.tau_a, self.kappa = spec, N, tau_a, kappa
        self.tan_max = np.tan(np.radians(theta_max_deg))
        self.dt_min, self.dt_max = dt_min, dt_max
        w = spec["wind"]
        self.mean, self.shear = float(w["mean"]), float(w["shear"])
        self.sig_g, self.tau_g = float(w["gust_std"]), max(float(w["gust_tau"]), 1e-3)
        # error of the online gust estimate: measured RMS 0.30-0.71 m/s^2 for gust std 0.3-1.2 (q5_wind_oracle.md)
        sig_e = min(self.sig_g, 0.2 + 0.42 * self.sig_g) if self.sig_g > 0 else 0.0
        self.t_tube, self.s_tube = prs_sigma(self.sig_g, self.tau_g, sig_e, tau_a=tau_a)
        self.y_grid = np.arange(-0.5, 14.0, 0.05)
        self.x_lo, self.x_hi = slab_intervals(spec, self.y_grid)
        self.pad_half = 0.5 * (spec["pad"][1] - spec["pad"][0])
        self.pad_margin = pad_margin
        self._build(q_x, q_v, r_u, r_du, q_xN, q_vN, rho)
        self.fails = 0
        # OSQP ships with cvxpy; fall back to Clarabel (also a QP solver) if a server lacks it
        self.solver = cp.OSQP if "OSQP" in cp.installed_solvers() else cp.CLARABEL

    def _build(self, q_x, q_v, r_u, r_du, q_xN, q_vN, rho):
        N = self.N
        X, V, A = cp.Variable(N + 1), cp.Variable(N + 1), cp.Variable(N + 1)
        U, S = cp.Variable(N), cp.Variable(N + 1, nonneg=True)
        self.p = dict(x0=cp.Parameter(), v0=cp.Parameter(), a0=cp.Parameter(), dt=cp.Parameter(nonneg=True),
                      dt2=cp.Parameter(nonneg=True), beta=cp.Parameter(nonneg=True), omb=cp.Parameter(nonneg=True),
                      wx=cp.Parameter(N), wv=cp.Parameter(N), lo=cp.Parameter(N + 1), hi=cp.Parameter(N + 1),
                      umax=cp.Parameter(N, nonneg=True), xN=cp.Parameter(nonneg=True))
        p = self.p
        cons = [X[0] == p["x0"], V[0] == p["v0"], A[0] == p["a0"],
                X[1:] == X[:-1] + p["dt"] * V[:-1] + p["dt2"] * A[:-1] + p["wx"],
                V[1:] == V[:-1] + p["dt"] * A[:-1] + p["wv"],
                A[1:] == p["beta"] * A[:-1] + p["omb"] * U,
                cp.abs(U) <= p["umax"],
                X >= p["lo"] - S, X <= p["hi"] + S]
        cost = (q_x * cp.sum_squares(X[1:]) + q_v * cp.sum_squares(V[1:]) + r_u * cp.sum_squares(U)
                + r_du * cp.sum_squares(cp.diff(U)) + q_xN * cp.square(X[N]) + q_vN * cp.square(V[N])
                + rho * cp.sum(S) + 10.0 * rho * cp.sum_squares(S)
                + 50.0 * cp.square(cp.pos(cp.abs(X[N]) - p["xN"])))
        self.prob = cp.Problem(cp.Minimize(cost), cons)
        self.U = U
        self.X = X

    def interval(self, y):
        return np.interp(y, self.y_grid, self.x_lo), np.interp(y, self.y_grid, self.x_hi)

    def solve(self, s, xi_hat, a_lat_now, prof_t, prof_y, prof_ath):
        """Lateral thrust acceleration to command now. s = [x, y, vx, vy, theta, omega, m] (pad frame);
        prof_*: predicted vertical motion (vertical_profile)."""
        N = self.N
        t_go = max(float(prof_t[-1]), 1e-3)
        dt = float(np.clip(t_go / N, self.dt_min, self.dt_max))
        tk = dt * np.arange(N + 1)
        yk = np.interp(tk, prof_t, prof_y)
        athk = np.interp(tk[:-1] + 0.5 * dt, prof_t, prof_ath)
        tm = tk[:-1] + 0.5 * dt
        ym = np.interp(tm, prof_t, prof_y)
        w = self.mean + self.shear * (ym + LEG_DOWN) / 10.0 + xi_hat * np.exp(-tm / self.tau_g)
        lo, hi = self.interval(yk)
        r = self.kappa * np.interp(tk, self.t_tube, self.s_tube)
        lo, hi = lo + r, hi - r
        mid = np.where(lo > hi, 0.5 * (lo + hi), 0.0)           # no room left: aim at the middle of the interval
        lo, hi = np.where(lo > hi, mid, lo), np.where(lo > hi, mid, hi)
        beta = float(np.exp(-dt / self.tau_a))
        p = self.p
        p["x0"].value, p["v0"].value, p["a0"].value = float(s[0]), float(s[2]), float(a_lat_now)
        p["dt"].value, p["dt2"].value, p["beta"].value, p["omb"].value = dt, 0.5 * dt * dt, beta, 1.0 - beta
        p["wx"].value, p["wv"].value = 0.5 * dt * dt * w, dt * w
        p["lo"].value, p["hi"].value = lo, hi
        p["umax"].value = self.tan_max * np.maximum(athk, 1.0)
        p["xN"].value = max(self.pad_half - self.pad_margin, 0.1)
        try:
            if self.solver == cp.OSQP:
                self.prob.solve(solver=cp.OSQP, warm_start=True, eps_abs=1e-4, eps_rel=1e-4, max_iter=4000)
            else:
                self.prob.solve(solver=self.solver)
        except cp.error.SolverError:
            self.fails += 1
            return None
        if self.prob.status not in ("optimal", "optimal_inaccurate") or self.U.value is None:
            self.fails += 1
            return None
        return float(self.U.value[0])
