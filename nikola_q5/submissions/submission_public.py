"""Question 5 leaderboard submission, PUBLIC-TUNED variant (made at the user's request).

The same controller as submission.py, but every scenario uses the setting that scored best on the 10 public seeds
(hazard_cascade.PUBLIC_TUNED, chosen by scripts/q5_public_tune.py and q5_public_select.py). The settings depend
only on the scenario, never on the seed. This maximizes the public leaderboard; on unseen seeds (the private
ranking) the robust submission.py is expected to do as well or better.

Build its zip with:  python scripts/make_submission_zip.py --public   (dist/submission_public.zip, where this file
is stored as submission.py). Only obs, info["state"], info["t"] and spec are used.
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hazard_cascade import make_policy as _make_hazard    # noqa: E402


def make_policy(spec):
    return _make_hazard(spec, public_tuned=True)
