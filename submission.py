"""Earlier Q5 candidate. The final Codabench ZIP is nikola_q5/dist/submission.zip.

Local evaluation: python -m lander.evaluate --policy submission.py --split train --n 20
"""
from lander.challenge import RobustLander


def make_policy(spec):
    return RobustLander(spec)
