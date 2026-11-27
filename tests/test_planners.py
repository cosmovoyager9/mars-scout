import math

import numpy as np
from scipy.sparse import lil_matrix
from scipy.sparse.csgraph import dijkstra

from marsscout.planners import DStarLite, astar, line_cost, path_cost, shortcut, smooth, track_cost


def reference_cost(cost: np.ndarray, start: tuple[int, int], goal: tuple[int, int]) -> float:
    """Same move costs, solved by SciPy's Dijkstra as an independent check."""
    rows, cols = cost.shape
    graph = lil_matrix((rows * cols, rows * cols))
    for r in range(rows):
        for c in range(cols):
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    rr, cc = r + dr, c + dc
                    if (
                        (dr or dc)
                        and 0 <= rr < rows
                        and 0 <= cc < cols
                        and np.isfinite(cost[r, c] + cost[rr, cc])
                    ):
                        graph[r * cols + c, rr * cols + cc] = (
                            math.hypot(dr, dc) * 0.5 * (cost[r, c] + cost[rr, cc])
                        )
    return dijkstra(graph.tocsr(), indices=start[0] * cols + start[1])[goal[0] * cols + goal[1]]


def test_path_is_connected_and_optimal_on_random_grids() -> None:
    rng = np.random.default_rng(0)
    for _ in range(5):
        cost = 1.0 + rng.random((15, 20)) * 3
        cost[rng.random(cost.shape) < 0.2] = np.inf
        cost[0, 0] = cost[14, 19] = 1.0
        path = astar(cost, (0, 0), (14, 19))
        expected = reference_cost(cost, (0, 0), (14, 19))
        if not path:
            assert np.isinf(expected)
            continue
        assert all(max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1 for a, b in zip(path, path[1:]))
        assert np.isclose(path_cost(cost, path), expected)


def test_goes_around_a_wall() -> None:
    cost = np.ones((10, 10))
    cost[:8, 5] = np.inf
    path = astar(cost, (0, 0), (0, 9))
    assert path[0] == (0, 0) and path[-1] == (0, 9)
    assert all(np.isfinite(cost[cell]) for cell in path)
    assert any(row >= 8 for row, _ in path)


def test_unreachable_or_blocked_goal_gives_empty_path() -> None:
    cost = np.ones((10, 10))
    cost[:, 5] = np.inf
    assert astar(cost, (0, 0), (0, 9)) == []
    assert astar(np.ones((5, 5)), (0, 0), (0, 0)) == [(0, 0)]
    cost = np.ones((5, 5))
    cost[4, 4] = np.inf
    assert astar(cost, (0, 0), (4, 4)) == []


def test_path_cost() -> None:
    cost = np.array([[1.0, 2.0], [4.0, 3.0]])
    assert path_cost(cost, [(0, 0)]) == 0.0
    assert np.isclose(path_cost(cost, [(0, 0), (0, 1), (1, 0)]), 1.5 + math.sqrt(2.0) * 3.0)
    cost[0, 1] = np.inf
    assert path_cost(cost, [(0, 0), (0, 1), (1, 0)]) == np.inf


def test_dstar_lite_matches_astar_while_the_map_changes_and_the_rover_moves() -> None:
    rng = np.random.default_rng(1)
    for _ in range(5):
        cost = 1.0 + rng.random((15, 20)) * 3
        start, goal = (0, 0), (14, 19)
        planner = DStarLite(cost, goal)
        for _ in range(30):
            cells = rng.choice(cost.size, size=6, replace=False)
            cells = cells[(cells != start[0] * 20 + start[1]) & (cells != goal[0] * 20 + goal[1])]
            cost.flat[cells] = np.where(
                rng.random(cells.size) < 0.4, np.inf, 1.0 + rng.random(cells.size) * 3
            )
            planner.update(cells)
            path = planner.plan(start)
            expected = astar(cost, start, goal)
            assert bool(path) == bool(expected)
            if path:
                assert path[0] == start and path[-1] == goal
                assert np.isclose(path_cost(cost, path), path_cost(cost, expected))
                start = path[1] if len(path) > 2 else start


def test_line_cost_is_length_times_the_ground_under_it() -> None:
    cost = np.ones((10, 10))
    cost[:, 5:] = 3.0
    assert np.isclose(
        line_cost(cost, 2.0, 0.0, 2.0, 9.0), 4.5 + 3 * 4.5
    )  # the boundary between the columns is at 4.5
    assert np.isclose(line_cost(cost, 0.0, 0.0, 3.0, 4.0), 5.0)
    cost[4, 2] = np.inf
    assert np.isinf(line_cost(cost, 4.0, 0.0, 4.0, 4.0)) and np.isfinite(line_cost(cost, 3.0, 0.0, 3.0, 4.0))
    assert np.isclose(track_cost(np.ones((10, 10)), np.array([[0.0, 0.0], [3.0, 4.0], [3.0, 9.0]])), 10.0)


def test_smoothing_straightens_a_staircase_but_never_through_blocked_or_costlier_ground() -> None:
    open_ground = np.ones((40, 40))
    stairs = astar(open_ground, (2, 2), (12, 32))
    assert np.array_equal(smooth(open_ground, stairs, reach=60), [[2, 2], [12, 32]])  # one straight line
    assert len(smooth(open_ground, stairs, reach=10)) == 4  # looking only 10 cells ahead: three legs

    walled = np.ones((40, 40))
    walled[20, :30] = np.inf
    legs = smooth(walled, astar(walled, (5, 5), (35, 5)), reach=60)
    assert np.isfinite(track_cost(walled, legs)) and len(legs) <= 6
    assert track_cost(walled, legs) < path_cost(walled, astar(walled, (5, 5), (35, 5)))

    # A costly band the grid route goes around: the straight line through it would cost more, so it is not
    # taken.
    band = np.ones((40, 40))
    band[10:30, 5:35] = 6.0
    around = astar(band, (20, 2), (20, 37))
    assert (
        track_cost(band, smooth(band, around, reach=60))
        <= path_cost(band, around)
        < line_cost(band, 20.0, 2.0, 20.0, 37.0)
    )
    assert shortcut(band, 20.0, 2.0, np.array(around), 60) < len(around) - 1
