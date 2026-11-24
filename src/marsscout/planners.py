"""Grid path planning on a cost map (8-connected moves; inf cost = impassable).

The search loop is compiled with numba: in plain Python one plan across a 2 km, 1 m grid
took 42-70 s, far too slow for replanning.
"""

from __future__ import annotations

import heapq
import math

import numpy as np
from numba import njit

Cell = tuple[int, int]

SQRT2 = math.sqrt(2.0)
D_ROW = np.array([-1, -1, -1, 0, 0, 1, 1, 1])
D_COL = np.array([-1, 0, 1, -1, 1, -1, 0, 1])
LENGTH = np.array([SQRT2, 1.0, SQRT2, 1.0, 1.0, SQRT2, 1.0, SQRT2])


@njit(cache=True)
def octile_distance(r0: int, c0: int, r1: int, c1: int) -> float:
    """Shortest 8-connected distance in cells; never overestimates since every cell costs >= 1."""
    d_row, d_col = abs(r0 - r1), abs(c0 - c1)
    return max(d_row, d_col) + (SQRT2 - 1.0) * min(d_row, d_col)


@njit(cache=True)
def search(cost: np.ndarray, start: int, goal: int) -> np.ndarray:
    """A* over flat cell indices. Returns each reached cell's predecessor (-1 = none)."""
    rows, cols = cost.shape
    goal_r, goal_c = goal // cols, goal % cols
    best = np.full(rows * cols, np.inf)
    parent = np.full(rows * cols, -1, dtype=np.int64)
    best[start] = 0.0
    frontier = [(octile_distance(start // cols, start % cols, goal_r, goal_c), 0.0, start)]

    while frontier:
        _, g, cell = heapq.heappop(frontier)
        if cell == goal:
            break
        if g > best[cell]:
            continue  # stale queue entry; this cell was already reached more cheaply
        row, col = cell // cols, cell % cols
        for k in range(8):
            r, c = row + D_ROW[k], col + D_COL[k]
            if r < 0 or r >= rows or c < 0 or c >= cols:
                continue
            new_g = g + LENGTH[k] * 0.5 * (cost[row, col] + cost[r, c])
            neighbour = r * cols + c
            if new_g < best[neighbour]:
                best[neighbour] = new_g
                parent[neighbour] = cell
                heapq.heappush(frontier, (new_g + octile_distance(r, c, goal_r, goal_c), new_g, neighbour))
    return parent


def path_cost(cost: np.ndarray, path: list[Cell]) -> float:
    """Cost of driving along path, by the same rule A* minimises (inf if it crosses a blocked cell)."""
    if len(path) < 2:
        return 0.0
    rows, cols = np.array(path).T
    along = cost[rows, cols]
    length = np.where((np.diff(rows) != 0) & (np.diff(cols) != 0), SQRT2, 1.0)
    return float(np.sum(length * 0.5 * (along[:-1] + along[1:])))


def astar(cost: np.ndarray, start: Cell, goal: Cell) -> list[Cell]:
    """Cheapest path from start to goal, both included; [] if the goal can't be reached.

    Moving between neighbours costs the step length (1 or sqrt 2) times the mean of the two cells' costs.
    """
    if not (math.isfinite(cost[start]) and math.isfinite(cost[goal])):
        return []
    cols = cost.shape[1]
    start_index, goal_index = start[0] * cols + start[1], goal[0] * cols + goal[1]
    parent = search(cost, start_index, goal_index)
    if goal_index != start_index and parent[goal_index] == -1:
        return []

    path = [goal_index]
    while path[-1] != start_index:
        path.append(int(parent[path[-1]]))
    return [divmod(index, cols) for index in reversed(path)]
