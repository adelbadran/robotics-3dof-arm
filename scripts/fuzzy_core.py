#!/usr/bin/env python3
"""Fuzzy engine for the 3-DOF arm. No ROS in this file.

Seven membership levels for error, error rate and output:
NB, NM, NS, ZE, PS, PM, PB on the scaled universe [-1, 1].
Inference is Mamdani min/max with a 7x7 rule base, and
defuzzification is the centroid (height) method over level centers.
"""

LEVELS = ["NB", "NM", "NS", "ZE", "PS", "PM", "PB"]
CENTERS = [-1.0, -2.0 / 3.0, -1.0 / 3.0, 0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0]
WIDTH = 1.0 / 3.0

# RULES rows: error NB..PB, columns: error_rate NB..PB.
# Output follows the combined offset of error and error rate, so a
# large error brakes to ZE when the joint is already rushing back.
RULES = [
    ["NB", "NB", "NB", "NB", "NM", "NS", "ZE"],
    ["NB", "NB", "NB", "NM", "NS", "ZE", "PS"],
    ["NB", "NB", "NM", "NS", "ZE", "PS", "PM"],
    ["NB", "NM", "NS", "ZE", "PS", "PM", "PB"],
    ["NM", "NS", "ZE", "PS", "PM", "PB", "PB"],
    ["NS", "ZE", "PS", "PM", "PB", "PB", "PB"],
    ["ZE", "PS", "PM", "PB", "PB", "PB", "PB"],
]


def trimf(x, a, b, c):
    if x <= a or x >= c:
        return 0.0
    if x < b:
        return (x - a) / (b - a)
    if x > b:
        return (c - x) / (c - b)
    return 1.0


def memberships(x):
    degrees = {}
    for level, center in zip(LEVELS, CENTERS):
        degrees[level] = trimf(x, center - WIDTH, center, center + WIDTH)
    return degrees


def clamp(value, low, high):
    return max(low, min(high, value))


def scale_in(value, real_max, scaled_max):
    clamped = clamp(value, -real_max, real_max)
    return clamped / real_max * scaled_max


def scale_out(scaled, real_max, scaled_max):
    clamped = clamp(scaled, -scaled_max, scaled_max)
    return clamped / scaled_max * real_max


def infer(error_scaled, rate_scaled):
    error_degrees = memberships(error_scaled)
    rate_degrees = memberships(rate_scaled)
    strengths = {}
    for level in LEVELS:
        strengths[level] = 0.0
    for i, error_level in enumerate(LEVELS):
        for j, rate_level in enumerate(LEVELS):
            firing = min(error_degrees[error_level], rate_degrees[rate_level])
            output_level = RULES[i][j]
            strengths[output_level] = max(strengths[output_level], firing)
    return strengths


def defuzzify(strengths):
    numerator = 0.0
    denominator = 0.0
    for level, center in zip(LEVELS, CENTERS):
        numerator += strengths[level] * center
        denominator += strengths[level]
    if denominator == 0:
        return 0.0
    return numerator / denominator


def compute_effort(error, error_rate, config):
    error_scaled = scale_in(
        error, config["error"]["real_max"], config["error"]["scaled_max"]
    )
    rate_scaled = scale_in(
        error_rate,
        config["error_rate"]["real_max"],
        config["error_rate"]["scaled_max"],
    )
    output_scaled = defuzzify(infer(error_scaled, rate_scaled))
    return scale_out(
        output_scaled, config["output"]["real_max"], config["output"]["scaled_max"]
    )
