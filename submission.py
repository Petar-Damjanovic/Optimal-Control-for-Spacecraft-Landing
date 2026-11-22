"""Q5 entrypoint. Upload this file together with the complete lander/ folder.

Local evaluation: python -m lander.evaluate --policy submission.py --split train --n 20
"""
from lander.challenge import RobustLander


def make_policy(spec):
    return RobustLander(spec)
