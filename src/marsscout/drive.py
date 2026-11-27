"""Driving a six-wheel rover whose four corner wheels steer: wheel commands and a simple route follower."""

from __future__ import annotations

import numpy as np


def wheel_commands(
    speed_m_s: float, turn_rad_s: float, wheels_xy_m: np.ndarray, radius_m: float
) -> tuple[np.ndarray, np.ndarray]:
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


def pure_pursuit(
    xy_m: np.ndarray,
    heading_rad: float,
    route_xy_m: np.ndarray,
    lookahead_m: float,
    top_speed_m_s: float,
    wheels_xy_m: np.ndarray,
    spot_turn_rad: float = 0.8,
) -> tuple[float, float]:
    """Forward speed (m/s) and turn rate (rad/s, left positive) that take the rover along a route.

    Aim at the route point `lookahead_m` beyond the point closest to the rover and drive the
    circular arc that passes through it. If the aim point is more than `spot_turn_rad` off the
    rover's heading, turn on the spot first. The fastest wheel always rolls at the top speed.
    """
    here, route = np.asarray(xy_m, dtype=float), np.asarray(route_xy_m, dtype=float)
    ahead = route[np.argmin(np.hypot(*(route - here).T)) :]
    along = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(ahead, axis=0).T))])
    gap = ahead[min(np.searchsorted(along, lookahead_m), len(ahead) - 1)] - here
    distance = np.hypot(*gap)
    if distance < 1e-6:
        return 0.0, 0.0
    off = (np.arctan2(gap[1], gap[0]) - heading_rad + np.pi) % (2 * np.pi) - np.pi
    speed, turn = (0.0, np.sign(off)) if abs(off) > spot_turn_rad else (1.0, 2 * np.sin(off) / distance)

    x, y = np.asarray(wheels_xy_m, dtype=float).T
    fastest_wheel = np.hypot(speed - turn * y, turn * x).max()
    return float(speed * top_speed_m_s / fastest_wheel), float(turn * top_speed_m_s / fastest_wheel)
