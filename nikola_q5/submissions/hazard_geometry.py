"""Geometry for the hazard-aware guidance of Question 5 (pad frame, metres; all polygons convex and CCW).

  inflate          Minkowski sum of a hazard with the lander's bounding box: the lander (a box around its centre of
                   mass) avoids the hazard  <=>  its centre of mass avoids the inflated polygon
  closest_points   closest point, signed distance and outward normal of a convex polygon, for many points at once;
                   gives the separating half-plane  n . r >= n . q  used by the SCP linearization
  segments_clear   does a segment stay out of the interior of a convex polygon (separating-axis test)?
  Roadmap          visibility graph on the inflated hazards: the shortest collision-free polyline from the current
                   position to the gate, which fixes on which side of each hazard the trajectory passes
  resample         points equally spaced in arc length along a polyline (the first SCP reference)
"""
import numpy as np


def convex_hull(pts):
    """Andrew's monotone chain; hull vertices counter-clockwise."""
    P = sorted(set(map(tuple, np.round(np.asarray(pts, float), 12))))
    if len(P) <= 2:
        return np.array(P)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in P:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(P):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1])


def inflate(poly, hx, hy):
    """Minkowski sum of a convex polygon with the box [-hx, hx] x [-hy, hy]."""
    poly = np.asarray(poly, float)
    corners = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
    return convex_hull((poly[:, None, :] + corners[None, :, :]).reshape(-1, 2))


def closest_points(poly, P):
    """For each row p of P: the closest point q of the convex polygon, the signed distance d (< 0 inside) and the
    unit normal n pointing from the polygon towards p (inside: the normal of the nearest edge). The half-plane
    n . r >= n . q contains p and none of the polygon's interior (projection theorem)."""
    V = np.asarray(poly, float)
    P = np.atleast_2d(np.asarray(P, float))
    A, E = V, np.roll(V, -1, axis=0) - V
    L2 = np.sum(E * E, axis=1)
    nrm = np.c_[E[:, 1], -E[:, 0]] / np.sqrt(L2)[:, None]        # outward edge normals
    D = P[:, None, :] - A[None, :, :]                             # (M, m, 2)
    sd = np.einsum("kmi,mi->km", D, nrm)                          # signed distance to each edge line
    t = np.clip(np.einsum("kmi,mi->km", D, E) / L2, 0.0, 1.0)
    Q = A[None] + t[..., None] * E[None]                          # closest point on each edge
    dist = np.linalg.norm(P[:, None, :] - Q, axis=2)
    rows = np.arange(len(P))
    j = np.argmin(dist, axis=1)
    q, d = Q[rows, j], dist[rows, j]
    n = (P - q) / np.maximum(d, 1e-9)[:, None]
    inside = np.all(sd <= 0.0, axis=1)
    je = np.argmax(sd, axis=1)                                    # nearest edge from inside
    pen = sd[rows, je]
    q = np.where(inside[:, None], P - pen[:, None] * nrm[je], q)
    d = np.where(inside, pen, d)
    n = np.where(inside[:, None], nrm[je], n)
    return q, d, n


def segments_clear(poly, A, B, eps=1e-7):
    """True for each segment A[i]-B[i] that does not enter the interior of the convex polygon (touching is
    allowed). Separating-axis test on the polygon's edge normals and on the segment's normal."""
    V = np.asarray(poly, float)
    A, B = np.atleast_2d(A), np.atleast_2d(B)
    E = np.roll(V, -1, axis=0) - V
    axes = np.c_[E[:, 1], -E[:, 0]]
    pv = V @ axes.T
    pmin, pmax = pv.min(axis=0), pv.max(axis=0)
    pa, pb = A @ axes.T, B @ axes.T
    sep = np.any((np.maximum(pa, pb) <= pmin + eps) | (np.minimum(pa, pb) >= pmax - eps), axis=1)
    d = B - A
    sn = np.c_[d[:, 1], -d[:, 0]]
    proj = V @ sn.T                                               # (m, M)
    s0 = np.sum(A * sn, axis=1)
    scale = np.maximum(np.linalg.norm(sn, axis=1), 1e-12)
    sep2 = (proj.min(axis=0) >= s0 - eps * scale) | (proj.max(axis=0) <= s0 + eps * scale)
    return sep | sep2


def resample(path, n):
    """n + 1 points equally spaced in arc length along the polyline `path`."""
    path = np.asarray(path, float)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(seg)]
    if s[-1] < 1e-9:
        return np.repeat(path[:1], n + 1, axis=0)
    u = np.linspace(0.0, s[-1], n + 1)
    return np.c_[np.interp(u, s, path[:, 0]), np.interp(u, s, path[:, 1])]


class Roadmap:
    """Visibility graph on the vertices of the inflated hazards (pushed slightly outwards), restricted to the map.
    The vertex-to-vertex edges and the vertex-to-goal edges are computed once; a query only adds the start."""

    def __init__(self, obstacles, bounds, goal, push=0.08):
        self.obs = [np.asarray(P, float) for P in obstacles]
        self.goal = np.asarray(goal, float)
        (xlo, xhi), (ylo, yhi) = bounds
        nodes = []
        for P in self.obs:
            c = P.mean(axis=0)
            for v in P:
                u = v - c
                nodes.append(v + push * u / np.linalg.norm(u))
        nodes = np.array(nodes) if nodes else np.zeros((0, 2))
        keep = (nodes[:, 0] > xlo) & (nodes[:, 0] < xhi) & (nodes[:, 1] > ylo) & (nodes[:, 1] < yhi)
        for P in self.obs:
            keep &= closest_points(P, nodes)[1] > 0.0 if len(nodes) else keep
        self.nodes = nodes[keep]
        n = len(self.nodes)
        W = np.full((n, n), np.inf)
        if n > 1:
            I, J = np.triu_indices(n, 1)
            ok = self.clear(self.nodes[I], self.nodes[J])
            L = np.linalg.norm(self.nodes[I] - self.nodes[J], axis=1)
            W[I[ok], J[ok]] = L[ok]
            W[J[ok], I[ok]] = L[ok]
        self.W = W
        self.to_goal = (np.where(self.clear(self.nodes, np.repeat(self.goal[None], n, axis=0)),
                                 np.linalg.norm(self.nodes - self.goal, axis=1), np.inf) if n else np.zeros(0))

    def clear(self, A, B):
        ok = np.ones(len(np.atleast_2d(A)), dtype=bool)
        for P in self.obs:
            ok &= segments_clear(P, A, B)
        return ok

    def path(self, start):
        """Shortest collision-free polyline start -> goal (None if the start sees nothing)."""
        start = np.asarray(start, float)
        if self.clear(start[None], self.goal[None])[0]:
            return np.array([start, self.goal])
        n = len(self.nodes)
        if n == 0:
            return None
        vis = self.clear(np.repeat(start[None], n, axis=0), self.nodes)
        dist = np.where(vis, np.linalg.norm(self.nodes - start, axis=1), np.inf)
        prev = np.full(n, -1)
        done = np.zeros(n, dtype=bool)
        for _ in range(n):                                       # Dijkstra (dense)
            i = int(np.argmin(np.where(done, np.inf, dist)))
            if done[i] or not np.isfinite(dist[i]):
                break
            done[i] = True
            nd = dist[i] + self.W[i]
            better = nd < dist
            dist[better] = nd[better]
            prev[better] = i
        total = dist + self.to_goal
        k = int(np.argmin(total))
        if not np.isfinite(total[k]):
            return None
        seq = []
        while k != -1:
            seq.append(self.nodes[k])
            k = prev[k]
        return np.array([start] + seq[::-1] + [self.goal])
