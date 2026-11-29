"""Kalman filter of the wind gust (Question 5.2), a drop-in replacement for lander.wind.GustEstimator.

The gust is an Ornstein-Uhlenbeck process with known standard deviation sigma and correlation time tau
(spec["wind"]); the simulator updates it exactly as
    g_{k+1} = phi g_k + sigma sqrt(1 - phi^2) n_k,      phi = exp(-DT / tau),  n_k ~ N(0, 1).
The measurement is the lateral acceleration residual of the step just flown (as in GustEstimator):
    r_k = (v_x,k+1 - v_x,k) / DT - (engine acceleration + known mean wind and shear) = g_k + v_k,
whose noise v_k is the engine's random dispersion: white, unbiased, variance R_ON = 3.11 (m/s^2)^2 with the main
engine on and R_OFF = 0.013 with it off (scripts/q5_gust_noise.py, training seeds 300-311). The scalar Kalman filter
is then the minimum-variance estimate of the gust under this model: its gain weighs the noisy residual against
the gust's own dynamics, in every scenario from its own sigma and tau. The provided exponential filter
(fixed 0.4 s) instead passes so much engine noise that, in calm scenarios, its estimate is worse than no estimate.

Interface as GustEstimator: reset(), update(s, a_prev) -> estimate of the gust over the step about to be flown,
predict(t), attribute xi_hat.
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from lander.params import P as PARAMS          # noqa: E402
from lander.model import DT                    # noqa: E402
from lander.wind import known_wind, engine_powers   # noqa: E402

R_ON, R_OFF = 3.11, 0.013


class KalmanGust:
    def __init__(self, spec, params=PARAMS, r_on=R_ON, r_off=R_OFF):
        w = spec["wind"]
        self.wind, self.p, self.r_on, self.r_off = w, params, r_on, r_off
        self.sigma = float(w.get("gust_std", 0.0))
        self.gust_tau = float(w.get("gust_tau", 1.0)) or 1.0
        self.phi = float(np.exp(-DT / self.gust_tau))
        self.Q = self.sigma ** 2 * (1.0 - self.phi ** 2)
        self.reset()

    def reset(self):
        # prior of the first step's gust: the stationary distribution N(0, sigma^2)
        self.xi_hat, self.P, self.prev_s = 0.0, self.sigma ** 2, None

    def update(self, s, a_prev):
        """s: current state (x, y, vx, vy, theta, omega, m); a_prev: action applied over the step just flown."""
        if self.prev_s is not None:
            ps = self.prev_s
            pm, c = engine_powers(a_prev)
            a_model = ((self.p.F * pm * -np.sin(ps[4]) + self.p.F_side * c * np.cos(ps[4])) / ps[6]
                       + known_wind(self.wind, ps[1]))
            r = (s[2] - ps[2]) / DT - a_model            # gust of the step just flown + engine noise
            R = self.r_on if pm > 0 else self.r_off
            K = self.P / (self.P + R)                    # measurement update (the held estimate is that step's gust)
            self.xi_hat += K * (r - self.xi_hat)
            self.P *= 1.0 - K
            self.xi_hat *= self.phi                      # time update: the gust of the step about to be flown
            self.P = self.phi ** 2 * self.P + self.Q
        self.prev_s = np.array(s, dtype=float).copy()
        return self.xi_hat

    def predict(self, t):
        """Expected gust t seconds ahead: xi_hat * exp(-t / tau)."""
        return self.xi_hat * np.exp(-np.asarray(t) / self.gust_tau)
