import numpy as np

from marsscout.drive import wheel_commands

# Corner wheels and, at x = 0, the two middle wheels that cannot steer.
WHEELS = np.array([[1.2, 1.0], [1.2, -1.0], [0.0, 1.2], [0.0, -1.2], [-1.1, 1.0], [-1.1, -1.0]])
RADIUS = 0.25


def test_straight_ahead() -> None:
    steer, spin = wheel_commands(0.05, 0.0, WHEELS, RADIUS)
    assert np.allclose(steer, 0) and np.allclose(spin, 0.05 / RADIUS)
    steer, spin = wheel_commands(-0.05, 0.0, WHEELS, RADIUS)
    assert np.allclose(steer, 0) and np.allclose(spin, -0.05 / RADIUS)


def test_every_wheel_rolls_along_its_own_path() -> None:
    speed, turn = 0.04, 0.01  # a left turn about a point 4 m to the left
    steer, spin = wheel_commands(speed, turn, WHEELS, RADIUS)
    rolling = spin[:, None] * RADIUS * np.column_stack([np.cos(steer), np.sin(steer)])
    assert np.allclose(rolling, np.column_stack([speed - turn * WHEELS[:, 1], turn * WHEELS[:, 0]]))
    assert np.allclose(steer[2:4], 0)  # middle wheels stay straight
    assert steer[0] > 0 > steer[4]  # front wheels turn into the curve, rear wheels the other way
    assert spin[1] > spin[0]  # the outer wheel has further to go


def test_turning_on_the_spot_never_steers_past_a_quarter_turn() -> None:
    steer, spin = wheel_commands(0.0, 0.02, WHEELS, RADIUS)
    assert (np.abs(steer) <= np.pi / 2).all()
    assert (spin[[1, 3, 5]] > 0).all() and (spin[[0, 2, 4]] < 0).all()  # right side forwards, left side backwards
    assert np.allclose(np.abs(spin) * RADIUS, 0.02 * np.hypot(*WHEELS.T))
