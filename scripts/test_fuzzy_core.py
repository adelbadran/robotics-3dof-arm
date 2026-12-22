#!/usr/bin/env python3
"""Run the fuzzy engine on its own: python3 scripts/test_fuzzy_core.py"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from fuzzy_core import LEVELS, RULES, compute_effort, memberships

CONFIG = {
    "error": {"real_max": 3.14, "scaled_max": 1.0},
    "error_rate": {"real_max": 1.5, "scaled_max": 1.0},
    "output": {"real_max": 30.0, "scaled_max": 1.0},
}

if __name__ == "__main__":
    assert LEVELS == ["NB", "NM", "NS", "ZE", "PS", "PM", "PB"], LEVELS
    assert len(RULES) == 7 and all(len(row) == 7 for row in RULES), RULES
    # Rule base is antisymmetric: flipping both inputs flips the output.
    flip = dict(zip(LEVELS, reversed(LEVELS)))
    for i in range(7):
        for j in range(7):
            assert RULES[6 - i][6 - j] == flip[RULES[i][j]], (i, j)
    # Memberships peak at their own centers, NM and PM included.
    assert memberships(-2.0 / 3.0)["NM"] == 1.0
    assert memberships(2.0 / 3.0)["PM"] == 1.0
    assert memberships(0.0)["ZE"] == 1.0

    zero = compute_effort(0.0, 0.0, CONFIG)
    assert abs(zero) < 1e-9, zero

    big_positive = compute_effort(3.14, 0.0, CONFIG)
    assert big_positive > 20.0, big_positive

    big_negative = compute_effort(-3.14, 0.0, CONFIG)
    assert big_negative < -20.0, big_negative
    assert abs(big_positive + big_negative) < 1e-9

    small = compute_effort(0.3, 0.0, CONFIG)
    braking = compute_effort(0.3, -1.5, CONFIG)
    assert 0.0 < small < big_positive, small
    assert braking < small, braking

    # Effort grows monotonically with error at zero rate.
    efforts = [compute_effort(e, 0.0, CONFIG) for e in
               (-3.14, -2.0, -1.0, -0.3, 0.0, 0.3, 1.0, 2.0, 3.14)]
    assert efforts == sorted(efforts), efforts

    print("all fuzzy checks passed")
