"""Question 5 leaderboard submission (Windy Hazard Landing Challenge).

Current version: the hazard-aware LCvx cascade (hazard_cascade.py). On top of the tuned Question-4 cascade
(cascade_tuned.py), its SOCP guidance avoids every hazard and terrain segment by sequential convex programming with
separating half-planes on the hazards inflated by the lander's bounding box (hazard_geometry.py), plans with the
known wind (mean + altitude shear) and a gust forecast, and ends with a near-vertical approach cone.

For the leaderboard, zip this file with its helper modules AND the complete lander/ package (scripts/
make_submission_zip.py does it): the server's own lander package is the starter-kit template, whose Question 3-4
code raises NotImplementedError, so the completed lcvx.py and controllers.py must ship with the submission.
Test locally (from the starter_kit folder, inside the conda env):
    python -m lander.evaluate --policy submissions/submission.py --split train --n 20
    python -m lander.evaluate --policy submissions/submission.py --split public
Only obs, info["state"], info["t"] and spec are used.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hazard_cascade import make_policy as _make_hazard    # noqa: E402


def make_policy(spec):
    return _make_hazard(spec)
