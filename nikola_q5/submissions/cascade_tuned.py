"""Tuned LCvx cascade controller: the Question-4 cascade with changes that raise the B2 score.

The Question-4 controller in lander/controllers.py is left exactly as the assignment specifies; this file
subclasses it. The score is 100 per successful landing minus 5 x the fuel (seconds of full thrust), and the
cascade already lands ~99 % of the time, so the changes target fuel and the few wind-induced misses:
  * gate          the terminal descent (constant speed, near-hover thrust) cost ~40 % of the fuel: the gate is
                  lower and the descent faster (only where the lander can hover; light gravity keeps its gate)
  * allow_off     plan over [0, rho2] in every gravity, i.e. allow engine-off coasting; thrust demands below
                  the 50 % minimum are flown as 50 % pulses (the light-gravity machinery of the base class)
  * wind_ff       cancel the estimated lateral wind (known mean + shear + online gust estimate) in the
                  commanded acceleration
  * tgo_margin, derate, replan_every   the base class parameters
Only obs, info["state"], info["t"] and spec are used, as required for Question 5.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.append(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))   # last resort (see hazard_cascade.py)
from lander.controllers import CascadeController     # noqa: E402
from lander.params import P as PARAMS                # noqa: E402
from lander.wind import GustEstimator, known_wind    # noqa: E402

# chosen on held-out seeds 7000-7039 and checked on fresh seeds 8000-8099 (scripts/tune_b2.py, results/tune_b2.md):
# braking descent at 2 m/s^2 to 1 m/s (only with 2x that deceleration in reserve), wind cancelling in windy
# conditions, everything else as in Question 4. The environment variable CASCADE_TUNED overrides it for tuning.
CONFIG = dict(y_gate=1.0, v_gate=1.2, tgo_margin=1.1, derate=0.9, replan_every=25, allow_off=False, wind_ff=True,
              term_brake=2.0, v_td=1.0, y_gate_light=None, v_gate_light=None, brake_margin=2.0)


class TunedCascade(CascadeController):
    name = "LCvx cascade (tuned)"

    def __init__(self, spec, allow_off=False, wind_ff=False, term_brake=0.0, v_td=1.2, brake_margin=0.0, **kw):
        self.allow_off, self.wind_ff = allow_off, wind_ff
        self.term_brake, self.v_td, self.brake_margin = term_brake, v_td, brake_margin
        self.wind = spec["wind"]
        self.est = GustEstimator(spec) if wind_ff else None
        super().__init__(gravity=spec["gravity"], spec=spec, **kw)

    def reset(self):
        super().reset()
        self.a_prev, self.w_hat = np.array([-1.0, 0.0]), 0.0
        if getattr(self, "est", None) is not None:
            self.est.reset()

    def act(self, obs, info=None):
        if self.hover_possible is None:              # the base class would set it on its first call
            self.hover_possible = bool(self.a_min(self.p.m_dry) < -self.g) and not self.allow_off
            self.phase = "POWERED"
        if self.est is not None and info is not None:
            st = info["state"]
            self.w_hat = float(known_wind(self.wind, st[1]) + self.est.update(st, self.a_prev))
        a = super().act(obs, info)
        self.a_prev = np.asarray(a, dtype=float)
        return a

    def _terminal(self, s):
        """Below the gate: instead of descending at the constant gate speed (near-hover thrust the whole way),
        follow the braking profile v_y = -sqrt(v_td^2 + 2 a_b y): fall at minimum throttle until the profile is
        reached, then brake at a_b = term_brake so as to touch down at about v_td."""
        # deceleration the derated engine can add on top of hovering; brake late only with enough reserve
        # (heavy gravity has ~3.4 m/s^2, normal gravity ~5.4 m/s^2), otherwise keep the provided descent
        reserve = self.derate * self.p.rho2 / s[6] + self.g
        if self.term_brake <= 0 or self.a_min(s[6]) >= -self.g or reserve < self.brake_margin * self.term_brake:
            return super()._terminal(s)                       # light gravity keeps the provided pulse law
        speed = np.sqrt(self.v_td ** 2 + 2.0 * self.term_brake * max(s[1], 0.0))
        v_ref = np.array([np.clip(-0.3 * s[0], -0.3, 0.3), -speed])
        a_cmd = np.array([0.0, -self.g + self.term_brake]) + np.array([2.0, 3.0]) * (v_ref - s[2:4])
        return self._to_action(s, a_cmd, engine=True)

    def _to_action(self, s, a_cmd, engine=True, theta_ff=None, omega_ref=0.0, c_ff=0.0):
        if self.wind_ff:                             # the engine must also cancel the wind acceleration
            a_cmd = a_cmd - np.array([self.w_hat, 0.0])
        return super()._to_action(s, a_cmd, engine=engine, theta_ff=theta_ff, omega_ref=omega_ref, c_ff=c_ff)


def make_policy(spec):
    cfg = dict(CONFIG, **json.loads(os.environ.get("CASCADE_TUNED", "{}")))
    can_hover = PARAMS.rho1 / PARAMS.m_dry < abs(spec["gravity"])
    if can_hover:
        gate = dict(y_gate=cfg["y_gate"], v_gate=cfg["v_gate"])
    else:                                            # light gravity: its own gate (default: the base class one)
        gate = {k: cfg[k + "_light"] for k in ("y_gate", "v_gate") if cfg[k + "_light"] is not None}
    # without wind, the gust estimate only picks up engine noise: cancel the wind only when there is some
    windy = any(abs(float(spec["wind"].get(k, 0.0))) > 0 for k in ("mean", "shear", "gust_std"))
    return TunedCascade(spec, allow_off=cfg["allow_off"], wind_ff=cfg["wind_ff"] and windy, term_brake=cfg["term_brake"],
                        v_td=cfg["v_td"], brake_margin=cfg["brake_margin"], tgo_margin=cfg["tgo_margin"], derate=cfg["derate"],
                        replan_every=cfg["replan_every"], **gate)
