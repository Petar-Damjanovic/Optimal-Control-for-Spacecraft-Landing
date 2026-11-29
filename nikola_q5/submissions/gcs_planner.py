"""Graphs of Convex Sets (GCS) guidance for the lander (Question 5.1).

After T. Marcucci, M. Petersen, D. von Wrangel and R. Tedrake, "Motion Planning around Obstacles with Convex
Optimization" (arXiv:2205.04422), which builds on the shortest-path problem in GCS of Marcucci et al. [26].

1. Safe convex regions Q_i (paper, Section 2). The obstacle-free part of the map -- outside every hazard and terrain
   polygon inflated by the lander's bounding box -- is covered by convex polygons grown from seed points in the
   spirit of IRIS (Deits and Tedrake, the paper's ref. [5]): obstacles are visited in order of distance and, unless
   the region already excludes them, cut off by the half-plane tangent at their point closest to the seed; the seed
   then moves to the region's centroid and the region is grown again. Seeds are only placed where no region
   exists yet, the most open ones first, so a few large regions cover the map.
2. Graph (Section 5.1). One vertex per region, a pair of directed edges (i, j), (j, i) whenever Q_i and Q_j overlap
   (by at least `min_overlap` m^2), a source vertex (current position q0) connected to every region, a target vertex
   (the gate qT) connected from the regions that contain it.
3. Shortest path in GCS (Sections 4.1, 5.2-5.4). Region i carries a straight segment (Bezier curve of degree 1)
   with control points a_i, b_i in Q_i; the convex-hull property keeps the whole segment in Q_i. Edge (u, v) imposes
   continuity b_u = a_v; edges out of the source impose a_v = q0, edges into the target b_u = qT. The length of
   edge (u, v) is the length of u's segment plus a climbing penalty kappa * (b_u,y - a_u,y)^+ (climbing costs fuel).
4. Convex relaxation (Section 4.2 and ref. [26]). Binary edge indicators are relaxed to flows phi_e in [0, 1]; the
   vertex variables are replaced by perspective variables y_e = phi_e x_u, z_e = phi_e x_v constrained to the
   homogenized sets A_u y <= c_u phi_e; flow conservation, spatial conservation sum_in z_e = sum_out y_e, at most one
   unit of flow per vertex, and the two-cycle elimination of Appendix A.1 (phi_uv + phi_vu <= flow into u and v).
   The edge lengths are positively homogeneous, so their perspectives are themselves. The current position enters
   as a CVXPY parameter: the program is compiled once per scenario (DPP) and re-solved in milliseconds.
5. Rounding (Section 4.2). Randomized depth-first search with backtracking, following edge e with probability
   phi_e / sum(phi); distinct paths are evaluated by the small convex program (6) (shortest piecewise-linear path
   through the region sequence) and the cheapest is returned with the certified gap C_round / C_relax - 1.
"""
import numpy as np
import cvxpy as cp

from hazard_geometry import closest_points


# ------------------------------------------------------------------------------------------ polygon helpers
def clip_polygon(P, a, c):
    """Sutherland-Hodgman clip of a convex polygon P (CCW vertices) by the half-plane a . r <= c."""
    out, n = [], len(P)
    for i in range(n):
        cur, nxt = P[i], P[(i + 1) % n]
        dc, dn = a @ cur - c, a @ nxt - c
        if dc <= 0:
            out.append(cur)
        if dc * dn < 0:
            out.append(cur + dc / (dc - dn) * (nxt - cur))
    return np.array(out) if out else np.zeros((0, 2))


def faces(P):
    """Unit outward normals A and offsets c of a convex CCW polygon: P = {r : A r <= c}."""
    E = np.roll(P, -1, axis=0) - P
    L = np.linalg.norm(E, axis=1)
    k = L > 1e-9
    A = np.c_[E[k, 1], -E[k, 0]] / L[k, None]
    return A, np.sum(A * P[k], axis=1)


def area(P):
    if len(P) < 3:
        return 0.0
    x, y = P[:, 0], P[:, 1]
    return 0.5 * abs(x @ np.roll(y, -1) - y @ np.roll(x, -1))


def centroid(P):
    x, y = P[:, 0], P[:, 1]
    cr = x * np.roll(y, -1) - np.roll(x, -1) * y
    A = cr.sum() / 2.0
    if abs(A) < 1e-12:
        return P.mean(axis=0)
    return np.array([((x + np.roll(x, -1)) * cr).sum(), ((y + np.roll(y, -1)) * cr).sum()]) / (6.0 * A)


def intersect(P, Q):
    A, c = faces(Q)
    for a, cc in zip(A, c):
        P = clip_polygon(P, a, cc)
        if len(P) < 3:
            return np.zeros((0, 2))
    return P


def inside(F, p, tol=1e-9):
    A, c = F
    return bool(np.all(A @ p <= c + tol))


# ------------------------------------------------------------------------------------------ safe regions
def grow_region(seed, obstacles, box, iters=2):
    """IRIS-style convex obstacle-free polygon around `seed` (None if the seed is not free). As in IRIS the seed
    stays inside: a half-plane computed from the moved centre that would cut off the seed is replaced by the one
    tangent at the obstacle's point closest to the seed (both exclude the whole obstacle)."""
    (xlo, xhi), (ylo, yhi) = box
    square = np.array([[xlo, ylo], [xhi, ylo], [xhi, yhi], [xlo, yhi]], float)
    s0 = np.asarray(seed, float)
    if np.any(np.array([closest_points(O, s0[None])[1][0] for O in obstacles]) <= 1e-6):
        return None
    p, P = s0.copy(), None
    for _ in range(iters):
        d = np.array([closest_points(O, p[None])[1][0] for O in obstacles])
        if np.any(d <= 1e-6):
            p = s0.copy()
            d = np.array([closest_points(O, p[None])[1][0] for O in obstacles])
        P = square.copy()
        for j in np.argsort(d):
            if area(intersect(obstacles[j], P)) <= 1e-9:          # already excluded by the region
                continue
            q, _, n = closest_points(obstacles[j], p[None])
            q, n = q[0], n[0]
            if n @ s0 < n @ q - 1e-9:                              # would cut off the seed: tangent at s0 instead
                q, _, n = closest_points(obstacles[j], s0[None])
                q, n = q[0], n[0]
            P = clip_polygon(P, -n, float(-n @ q))                 # keep n . r >= n . q
            if len(P) < 3:
                return None
        p = centroid(P)
    return P


def decompose(obstacles, box, first_seeds=(), spacing=0.8, max_regions=40, min_area=0.1):
    """Cover the free space with IRIS-style regions; seeds only where no region exists yet, most open first."""
    (xlo, xhi), (ylo, yhi) = box
    xs = np.arange(xlo + spacing / 2, xhi, spacing)
    ys = np.arange(ylo + spacing / 2, yhi, spacing)
    grid = np.array([[x, y] for y in ys for x in xs])
    clear = np.min(np.stack([closest_points(O, grid)[1] for O in obstacles]), axis=0)
    grid = grid[clear > 0.05]
    grid = grid[np.argsort(-np.min(np.stack([closest_points(O, grid)[1] for O in obstacles]), axis=0))]
    regions = []
    for p in list(np.atleast_2d(first_seeds)) + list(grid):
        if len(regions) >= max_regions:
            break
        if any(inside(faces(R), p) for R in regions):
            continue
        R = grow_region(p, obstacles, box)
        if R is not None and area(R) >= min_area:
            regions.append(R)
    return regions


# ------------------------------------------------------------------------------------------ GCS planner
class GCSPlanner:
    def __init__(self, regions, goal, kappa=0.5, min_overlap=0.05, seed=0):
        self.regions = [np.asarray(R, float) for R in regions]
        self.F = [faces(R) for R in self.regions]
        self.goal = np.asarray(goal, float)
        self.kappa = kappa
        self.seed = seed
        K = len(self.regions)
        self.edges = [(i, j) for i in range(K) for j in range(K)
                      if i != j and area(intersect(self.regions[i], self.regions[j])) > min_overlap]
        self.tgt = [i for i in range(K) if inside(self.F[i], self.goal)]
        self._build()

    def _seg_cost(self, x4):
        return cp.norm(x4[2:4] - x4[0:2]) + self.kappa * cp.pos(x4[3] - x4[1])

    def _build(self):
        K, E, T = len(self.regions), self.edges, self.tgt
        self.q0 = cp.Parameter(2, name="q0")
        phi = cp.Variable(len(E), nonneg=True) if E else None
        Y = cp.Variable((len(E), 4)) if E else None
        Z = cp.Variable((len(E), 4)) if E else None
        phs, Zs = cp.Variable(K, nonneg=True), cp.Variable((K, 4))
        pht, Yt = cp.Variable(len(T), nonneg=True), cp.Variable((len(T), 4))
        cons, cost = [phs <= 1, pht <= 1, cp.sum(phs) == 1, cp.sum(pht) == 1], 0

        def persp(i, x4, f):                       # both control points of region i's segment, homogenized
            A, c = self.F[i]
            return [A @ x4[0:2] <= c * f, A @ x4[2:4] <= c * f]

        if E:
            cons.append(phi <= 1)
            for e, (u, v) in enumerate(E):
                cons += persp(u, Y[e], phi[e]) + persp(v, Z[e], phi[e]) + [Y[e, 2:4] == Z[e, 0:2]]
                cost = cost + self._seg_cost(Y[e])
        for i in range(K):
            cons += persp(i, Zs[i], phs[i]) + [Zs[i, 0:2] == self.q0 * phs[i]]
        for t, u in enumerate(T):
            cons += persp(u, Yt[t], pht[t]) + [Yt[t, 2:4] == self.goal * pht[t]]
            cost = cost + self._seg_cost(Yt[t])
        flow_in = []
        for v in range(K):
            ins = [e for e, (a, b) in enumerate(E) if b == v]
            outs = [e for e, (a, b) in enumerate(E) if a == v]
            tv = [t for t, u in enumerate(T) if u == v]
            fin = phs[v] + (cp.sum(phi[ins]) if ins else 0)
            fout = (cp.sum(phi[outs]) if outs else 0) + (pht[tv[0]] if tv else 0)
            zin = Zs[v] + (cp.sum(Z[ins], axis=0) if ins else 0)
            yout = (cp.sum(Y[outs], axis=0) if outs else 0) + (Yt[tv[0]] if tv else 0)
            cons += [fin == fout, fin <= 1, zin == yout]
            flow_in.append(fin)
        for e, (u, v) in enumerate(E):              # two-cycle elimination (Appendix A.1)
            if u < v and (v, u) in E:
                f = E.index((v, u))
                cons += [phi[e] + phi[f] <= flow_in[u], phi[e] + phi[f] <= flow_in[v]]
        self.vars = dict(phi=phi, phs=phs, pht=pht)
        self.relax = cp.Problem(cp.Minimize(cost), cons)

    # ---------------------------------------------------------------------- query
    def _round(self, phi, phs, pht, n_paths=5, trials=60):
        rng = np.random.default_rng(self.seed)          # same query -> same paths (reproducible episodes)
        succ = {"S": [(i, phs[i]) for i in range(len(self.regions))]}
        for e, (u, v) in enumerate(self.edges):
            succ.setdefault(u, []).append((v, phi[e]))
        for t, u in enumerate(self.tgt):
            succ.setdefault(u, []).append(("T", pht[t]))
        paths = []
        for _ in range(trials):
            path, dead = ["S"], set()
            while path and path[-1] != "T":
                cand = [(v, p) for v, p in succ.get(path[-1], []) if v not in path and v not in dead and p > 1e-6]
                if not cand:
                    dead.add(path.pop())
                    continue
                w = np.array([p for _, p in cand])
                path.append(cand[rng.choice(len(cand), p=w / w.sum())][0])
            if path and tuple(path[1:-1]) not in paths:
                paths.append(tuple(path[1:-1]))
            if len(paths) >= n_paths:
                break
        return paths

    def path_program(self, seq, q0):
        """Problem (6): the cheapest piecewise-linear path through the region sequence `seq`."""
        n = len(seq)
        a, b = cp.Variable((n, 2)), cp.Variable((n, 2))
        cons, cost = [a[0] == q0, b[n - 1] == self.goal], 0
        for k, i in enumerate(seq):
            A, c = self.F[i]
            cons += [A @ a[k] <= c, A @ b[k] <= c]
            if k + 1 < n:
                cons.append(b[k] == a[k + 1])
            cost = cost + cp.norm(b[k] - a[k]) + self.kappa * cp.pos(b[k, 1] - a[k, 1])
        prob = cp.Problem(cp.Minimize(cost), cons)
        try:
            prob.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            return np.inf, None
        if prob.status not in ("optimal", "optimal_inaccurate"):
            return np.inf, None
        return float(prob.value), np.vstack([np.asarray(q0, float)[None], b.value])

    def plan(self, q0):
        """Corridor from q0 to the goal: dict(seq, waypoints, c_relax, c_round, gap) or None."""
        self.q0.value = np.asarray(q0, float)
        try:
            self.relax.solve(solver=cp.CLARABEL)
        except cp.SolverError:
            return None
        if self.relax.status not in ("optimal", "optimal_inaccurate"):
            return None
        v = self.vars
        phi = np.clip(v["phi"].value, 0, 1) if v["phi"] is not None else np.zeros(0)
        best = None
        for seq in self._round(phi, np.clip(v["phs"].value, 0, 1), np.clip(v["pht"].value, 0, 1)):
            c, wps = self.path_program(seq, q0)
            if wps is not None and (best is None or c < best[0]):
                best = (c, seq, wps)
            if best is not None and best[0] <= self.relax.value * (1 + 1e-4):
                break                                   # certified globally optimal
        if best is None:
            return None
        c_round, seq, wps = best
        return dict(seq=list(seq), waypoints=wps, c_relax=float(self.relax.value), c_round=c_round,
                    gap=c_round / max(float(self.relax.value), 1e-9) - 1.0)
