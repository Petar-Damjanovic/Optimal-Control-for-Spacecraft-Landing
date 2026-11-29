"""Wasserstein distributionally robust tightening of the collision-avoidance constraints (Question 5.2).

After D. Kuhn, P. Mohajerin Esfahani, V.A. Nguyen and S. Shafieezadeh-Abadeh, "Wasserstein Distributionally Robust
Optimization: Theory and Applications in Machine Learning" (tutorial, arXiv:1908.08729), Theorems 5, 10, 18-19.

Uncertainty. xi in R^2 is the deviation of the flown centre of mass from the planned one, r_flown = r_plan + xi.
Its distribution P is unknown. We observe N samples xi_1, ..., xi_N (tracking errors logged on training seeds,
scripts/q5_collect_errors.py) and hedge against every distribution in the type-1 Wasserstein ball
    B_eps(P_N) = { Q : W_1(Q, P_N) <= eps },     P_N = (1/N) sum_i delta_{xi_i},     Euclidean transport cost,
which contains the true P with confidence 1 - beta once eps exceeds the radius eps_N(beta) of Theorem 18
(eps_N ~ N^(-1/2) for m = 2).

Constraint. A separating half-plane of the guidance SOCP reads n . r >= b (unit normal n, pointing to the safe
side). Safety of the FLOWN position is the chance constraint Q[ n . (r + xi) < b ] <= eta. We impose its
distributionally robust CVaR approximation
    sup_{Q in B_eps(P_N)}  CVaR_eta^Q( b - n . r - n . xi )  <=  0,
which implies the chance constraint for every Q in the ball, because VaR_eta <= CVaR_eta. With
CVaR_eta(L) = inf_tau { tau + E[(L - tau)^+] / eta } and, for fixed tau, the loss xi -> (b - n.r - n.xi - tau)^+
convex in xi with Lipschitz modulus ||n||_* = ||n||_2 = 1, Theorem 10 (p = 1, support R^2) gives the worst-case
expectation EXACTLY as the empirical expectation plus eps * Lip. Exchanging sup_Q and inf_tau only makes the
left-hand side larger, so the constraint is implied by
    n . r  >=  b  +  CVaR_eta^{P_N}( -n . xi )  +  eps / eta,
a deterministic tightening that is linear in r: the guidance problem remains an SOCP. The margin depends on the
direction n (gusts make the lateral errors larger than the vertical ones) and is tabulated over directions once.
"""
import os

import numpy as np

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wdro_errors.npz")


def empirical_cvar(losses, eta):
    """Column-wise CVaR_eta of the empirical distribution of the rows of `losses`: the mean of the worst eta-fraction
    of the samples (Rockafellar-Uryasev), the fractional sample counted with its fraction."""
    L = -np.sort(-np.asarray(losses, float), axis=0)              # descending
    n = L.shape[0]
    k = max(eta * n, 1e-9)
    kf = int(np.floor(k))
    s = L[:kf].sum(axis=0) + ((k - kf) * L[kf] if kf < n else 0.0)
    return s / k


class DRMargin:
    """Margin m(n) = CVaR_eta(-n . xi) + eps / eta of the robust half-plane n . r >= b + m(n), tabulated over
    the direction of the unit normal n (clipped at 0: the nominal inflation is never loosened)."""

    def __init__(self, samples, eta=0.05, eps=0.0, n_dirs=360):
        samples = np.asarray(samples, float).reshape(-1, 2)
        ang = np.linspace(-np.pi, np.pi, n_dirs, endpoint=False)
        normals = np.c_[np.cos(ang), np.sin(ang)]
        self.n_dirs, self.eta, self.eps, self.n_samples = n_dirs, eta, eps, len(samples)
        self.table = np.maximum(empirical_cvar(-(samples @ normals.T), eta) + eps / eta, 0.0)

    def __call__(self, normals):
        normals = np.asarray(normals, float)
        ang = np.arctan2(normals[..., 1], normals[..., 0])
        idx = np.round((ang + np.pi) / (2 * np.pi) * self.n_dirs).astype(int) % self.n_dirs
        return self.table[idx]


def load_samples(sid):
    """Tracking-error samples of scenario `sid` (all scenarios pooled if it is unknown); None if no data file."""
    if not os.path.exists(DATA):
        return None
    with np.load(DATA) as d:
        if sid in d.files:
            return d[sid]
        return np.vstack([d[k] for k in d.files])
