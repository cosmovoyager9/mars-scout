"""Wheel commands for a six-wheel rover whose four corner wheels steer."""

from __future__ import annotations

import numpy as np


def wheel_commands(speed_m_s: float, turn_rad_s: float, wheels_xy_m: np.ndarray, radius_m: float) -> tuple[np.ndarray, np.ndarray]:
    """Steering angle (rad, left positive) and spin (rad/s, forward positive) for every wheel.

    The body is to move forward at `speed_m_s` while turning left at `turn_rad_s`. A wheel at
    (x forward, y left) then travels over the ground with velocity (speed - turn * y, turn * x);
    it must point along that and roll at that pace, or it would scrub sideways.
    """
    x, y = np.asarray(wheels_xy_m, dtype=float).T
    forward, sideways = speed_m_s - turn_rad_s * y, turn_rad_s * x
    steer = np.arctan2(sideways, forward)
    spin = np.hypot(forward, sideways) / radius_m
    # Rather roll backwards than steer past a quarter turn.
    reverse = np.abs(steer) > np.pi / 2
    steer[reverse] -= np.sign(steer[reverse]) * np.pi
    spin[reverse] *= -1
    return steer, spin
