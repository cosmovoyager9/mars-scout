"""Grid path planning on a cost map (8-connected moves; inf cost = impassable).

Two planners with the same interface (`update(changed)`, `plan(start)`) and the same
cheapest-path answer:
  - AStar searches from scratch on every call.
  - DStarLite (Koenig & Likhachev, 2002) keeps each cell's cost-to-goal between calls and
    repairs only what the changed cells affect, so replanning while driving is much cheaper.

The search loops are compiled with numba: in plain Python one plan across a 2 km, 1 m grid
took 42-70 s, far too slow for replanning.

A grid route can only turn in steps of 45 degrees, so it zigzags where a rover would drive
straight. `shortcut` and `smooth` straighten it: a stretch of the route is replaced by the
straight line between its ends wherever that line crosses no blocked cell and costs no more
than the stretch it replaces. `track_cost` prices any such route of straight legs.
"""

from __future__ import annotations

import heapq
import math

import numpy as np
from numba import njit

Cell = tuple[int, int]

SQRT2 = math.sqrt(2.0)
KEY_MARGIN = 1e-9  # D* Lite: slack when comparing queue keys, far below any real cost difference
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


@njit(cache=True)
def line_cost(cost: np.ndarray, r0: float, c0: float, r1: float, c1: float) -> float:
    """Cost of driving the straight line between two points (in cells): for every cell the line crosses,
    the length inside it times that cell's cost. inf if it crosses a blocked cell."""
    length = math.hypot(r1 - r0, c1 - c0)
    if length == 0.0:
        return 0.0
    # Walk from cell border to cell border; borders lie halfway between cell centres. t runs from 0 to 1 along the line.
    row, col = int(math.floor(r0 + 0.5)), int(math.floor(c0 + 0.5))
    d_row, d_col = r1 - r0, c1 - c0
    step_row, step_col = (1 if d_row > 0 else -1), (1 if d_col > 0 else -1)
    next_row = (row + 0.5 * step_row - r0) / d_row if d_row != 0.0 else np.inf  # t at which the line leaves this row of cells
    next_col = (col + 0.5 * step_col - c0) / d_col if d_col != 0.0 else np.inf
    per_row = abs(1.0 / d_row) if d_row != 0.0 else np.inf
    per_col = abs(1.0 / d_col) if d_col != 0.0 else np.inf
    total, t = 0.0, 0.0
    while t < 1.0:
        leave = min(next_row, next_col, 1.0)
        if leave - t > 1e-12:  # a corner merely touched does not count
            if cost[row, col] == np.inf:
                return np.inf
            total += cost[row, col] * (leave - t) * length
        t = leave
        if next_row <= next_col:
            row += step_row
            next_row += per_row
        else:
            col += step_col
            next_col += per_col
    return total


@njit(cache=True)
def track_cost(cost: np.ndarray, track: np.ndarray) -> float:
    """Cost of driving straight from each point of the track (rows of [row, col], in cells) to the next."""
    total = 0.0
    for i in range(len(track) - 1):
        total += line_cost(cost, track[i, 0], track[i, 1], track[i + 1, 0], track[i + 1, 1])
    return total


@njit(cache=True)
def shortcut(cost: np.ndarray, row: float, col: float, route: np.ndarray, reach: int) -> int:
    """Index of the furthest route cell, at most `reach` cells along, that can be driven to in a straight line
    from (row, col) at no more cost than by following the route there. 0 only if even the next cell is blocked from here.

    `route` starts with the cell the point lies in.
    """
    if len(route) < 2:
        return 0
    along = line_cost(cost, row, col, route[1, 0], route[1, 1])
    if along == np.inf:
        return 0
    best = 1
    for j in range(2, min(len(route), reach + 1)):
        a, b = route[j - 1], route[j]
        length = SQRT2 if a[0] != b[0] and a[1] != b[1] else 1.0
        along += length * 0.5 * (cost[a[0], a[1]] + cost[b[0], b[1]])
        if line_cost(cost, row, col, b[0], b[1]) <= along + 1e-9:
            best = j
    return best


def smooth(cost: np.ndarray, path: list[Cell], reach: int) -> np.ndarray:
    """The route as straight legs between as few of its cells as `shortcut` allows: points [row, col], first and last kept."""
    route = np.array(path, dtype=np.int64).reshape(-1, 2)
    points, i = [route[0]], 0
    while i < len(route) - 1:
        i += max(1, shortcut(cost, float(route[i, 0]), float(route[i, 1]), route[i:], reach))
        points.append(route[i])
    return np.array(points, dtype=float)


class AStar:
    def __init__(self, cost: np.ndarray, goal: Cell) -> None:
        self.cost, self.goal = cost, goal

    def update(self, changed: np.ndarray) -> None:
        """Nothing to remember: every plan reads the whole cost map again."""

    def plan(self, start: Cell) -> list[Cell]:
        return astar(self.cost, start, self.goal)


@njit(cache=True)
def dstar_key(g: np.ndarray, rhs: np.ndarray, cell: int, start: int, km: float, cols: int) -> tuple[float, float]:
    """Queue priority: the cheapest route from start through this cell (estimated), then its cost-to-goal."""
    to_goal = min(g[cell], rhs[cell])
    return to_goal + octile_distance(cell // cols, cell % cols, start // cols, start % cols) + km, to_goal


@njit(cache=True)
def heap_sink(keys: np.ndarray, cells: np.ndarray, size: int, hole: int, k1: float, k2: float, cell: int) -> None:
    """Put an entry into the hole, first moving smaller children up so the smallest key stays on top."""
    while True:
        child = 2 * hole + 1
        if child >= size:
            break
        if child + 1 < size and (keys[child + 1, 0], keys[child + 1, 1]) < (keys[child, 0], keys[child, 1]):
            child += 1
        if (keys[child, 0], keys[child, 1]) >= (k1, k2):
            break
        keys[hole], cells[hole] = keys[child], cells[child]
        hole = child
    keys[hole, 0], keys[hole, 1], cells[hole] = k1, k2, cell


@njit(cache=True)
def heap_pop(keys: np.ndarray, cells: np.ndarray, count: np.ndarray) -> None:
    """Remove the top entry by sinking the last one from the top."""
    count[0] -= 1
    last = count[0]
    heap_sink(keys, cells, last, 0, keys[last, 0], keys[last, 1], cells[last])


@njit(cache=True)
def heap_drop_stale(keys: np.ndarray, cells: np.ndarray, count: np.ndarray, queued: np.ndarray) -> None:
    """Keep only entries that still match their cell's current key, then restore the heap order."""
    kept = 0
    for i in range(count[0]):
        if queued[cells[i], 0] == keys[i, 0] and queued[cells[i], 1] == keys[i, 1]:
            keys[kept], cells[kept] = keys[i], cells[i]
            kept += 1
    count[0] = kept
    for i in range(kept // 2 - 1, -1, -1):
        heap_sink(keys, cells, kept, i, keys[i, 0], keys[i, 1], cells[i])


@njit(cache=True)
def dstar_requeue(g, rhs, queued, keys, cells, count, cell: int, start: int, km: float, cols: int) -> None:
    """Queue the cell if its two cost-to-goal values disagree; otherwise mark it as not queued.

    Old heap entries are never removed one by one: `queued` holds each cell's current key,
    and entries that don't match it are skipped when popped (or dropped when the heap is full).
    """
    if g[cell] == rhs[cell]:
        queued[cell, 0] = np.inf
        return
    k1, k2 = dstar_key(g, rhs, cell, start, km, cols)
    if queued[cell, 0] == k1 and queued[cell, 1] == k2:
        return  # already queued with this key
    queued[cell, 0], queued[cell, 1] = k1, k2
    if count[0] == cells.size:
        heap_drop_stale(keys, cells, count, queued)
    hole = count[0]
    count[0] += 1
    while hole > 0 and (k1, k2) < (keys[(hole - 1) // 2, 0], keys[(hole - 1) // 2, 1]):
        keys[hole], cells[hole] = keys[(hole - 1) // 2], cells[(hole - 1) // 2]
        hole = (hole - 1) // 2
    keys[hole, 0], keys[hole, 1], cells[hole] = k1, k2, cell


@njit(cache=True)
def dstar_look_ahead(cost: np.ndarray, g: np.ndarray, cell: int) -> float:
    """rhs: the best "one move, then that neighbour's cost-to-goal" from this cell."""
    rows, cols = cost.shape
    row, col = cell // cols, cell % cols
    best = np.inf
    for k in range(8):
        r, c = row + D_ROW[k], col + D_COL[k]
        if 0 <= r < rows and 0 <= c < cols:
            best = min(best, LENGTH[k] * 0.5 * (cost[row, col] + cost[r, c]) + g[r * cols + c])
    return best


@njit(cache=True)
def dstar_cells_changed(cost, g, rhs, queued, keys, cells, count, changed: np.ndarray, start: int, goal: int, km: float) -> None:
    """A cell's cost changes the moves to all 8 neighbours, so re-examine the cell and its neighbours."""
    rows, cols = cost.shape
    for changed_cell in changed:
        row, col = changed_cell // cols, changed_cell % cols
        for d_row in range(-1, 2):
            for d_col in range(-1, 2):
                r, c = row + d_row, col + d_col
                if 0 <= r < rows and 0 <= c < cols and r * cols + c != goal:
                    rhs[r * cols + c] = dstar_look_ahead(cost, g, r * cols + c)
                    dstar_requeue(g, rhs, queued, keys, cells, count, r * cols + c, start, km, cols)


@njit(cache=True)
def dstar_repair(cost, g, rhs, queued, keys, cells, count, start: int, goal: int, km: float) -> None:
    """Process queued cells, cheapest first, until the start's cost-to-goal is settled."""
    rows, cols = cost.shape
    while count[0] > 0:
        k1, k2, cell = keys[0, 0], keys[0, 1], cells[0]
        if queued[cell, 0] != k1 or queued[cell, 1] != k2:
            heap_pop(keys, cells, count)  # stale entry
            continue
        # Stop once nothing queued can still matter to the start. The margin covers rounding: on ground
        # where cost equals the heuristic, a cell that matters can have a key one rounding error above the start's.
        if k1 > dstar_key(g, rhs, start, start, km, cols)[0] + KEY_MARGIN and rhs[start] == g[start]:
            break
        heap_pop(keys, cells, count)
        queued[cell, 0] = np.inf
        row, col = cell // cols, cell % cols
        if (k1, k2) < dstar_key(g, rhs, cell, start, km, cols):
            dstar_requeue(g, rhs, queued, keys, cells, count, cell, start, km, cols)  # queued before the rover moved; key is outdated
        elif g[cell] > rhs[cell]:
            # The cell got cheaper: accept the value and offer it to the neighbours.
            g[cell] = rhs[cell]
            for k in range(8):
                r, c = row + D_ROW[k], col + D_COL[k]
                if 0 <= r < rows and 0 <= c < cols and r * cols + c != goal:
                    neighbour = r * cols + c
                    through = LENGTH[k] * 0.5 * (cost[row, col] + cost[r, c]) + g[cell]
                    if through < rhs[neighbour]:
                        rhs[neighbour] = through
                        dstar_requeue(g, rhs, queued, keys, cells, count, neighbour, start, km, cols)
        else:
            # The cell got costlier: forget its value and let it and its neighbours look again.
            g[cell] = np.inf
            for d_row in range(-1, 2):
                for d_col in range(-1, 2):
                    r, c = row + d_row, col + d_col
                    if 0 <= r < rows and 0 <= c < cols and r * cols + c != goal:
                        rhs[r * cols + c] = dstar_look_ahead(cost, g, r * cols + c)
                        dstar_requeue(g, rhs, queued, keys, cells, count, r * cols + c, start, km, cols)


@njit(cache=True)
def dstar_route(cost: np.ndarray, g: np.ndarray, start: int, goal: int) -> np.ndarray:
    """Walk from start to goal, always taking the move with the cheapest move + cost-to-goal."""
    rows, cols = cost.shape
    route = [start]
    cell = start
    while cell != goal:
        if len(route) > cost.size:  # only possible if g is inconsistent; never loop until memory runs out
            return np.empty(0, dtype=np.int64)
        row, col = cell // cols, cell % cols
        best, best_cell = np.inf, -1
        for k in range(8):
            r, c = row + D_ROW[k], col + D_COL[k]
            if 0 <= r < rows and 0 <= c < cols:
                through = LENGTH[k] * 0.5 * (cost[row, col] + cost[r, c]) + g[r * cols + c]
                if through < best:
                    best, best_cell = through, r * cols + c
        cell = best_cell
        route.append(cell)
    return np.array(route)


class DStarLite:
    """Incremental planner. `cost` is read in place: change it, then report the changed cells with update().

    g is each cell's settled cost-to-goal; rhs is the same value recomputed one move ahead.
    Where they disagree, the cell is queued for repair.
    """

    def __init__(self, cost: np.ndarray, goal: Cell) -> None:
        self.cost = cost
        self.cols = cost.shape[1]
        self.goal = goal[0] * self.cols + goal[1]
        self.g = np.full(cost.size, np.inf)
        self.rhs = np.full(cost.size, np.inf)
        self.rhs[self.goal] = 0.0
        # Priority queue: a binary heap in arrays (cell i's key in heap_keys[i]), starting with just the goal.
        self.queued = np.full((cost.size, 2), np.inf)
        self.queued[self.goal] = 0.0
        self.heap_keys = np.zeros((cost.size, 2))
        self.heap_cells = np.full(cost.size, self.goal)
        self.heap_count = np.array([1])
        self.km = 0.0  # grows as the rover moves, so keys queued earlier stay comparable with new ones
        self.last_start: Cell | None = None
        self.changed: list[np.ndarray] = []

    def update(self, changed: np.ndarray) -> None:
        """Note cells (flat indices) whose cost changed; they are processed at the next plan()."""
        self.changed.append(changed)

    def plan(self, start: Cell) -> list[Cell]:
        start_index = start[0] * self.cols + start[1]
        if self.last_start is not None:
            self.km += octile_distance(*self.last_start, *start)
        self.last_start = start
        state = (self.cost, self.g, self.rhs, self.queued, self.heap_keys, self.heap_cells, self.heap_count)
        if self.changed:
            dstar_cells_changed(*state, np.concatenate(self.changed), start_index, self.goal, self.km)
            self.changed = []
        dstar_repair(*state, start_index, self.goal, self.km)
        if not math.isfinite(self.g[start_index]):
            return []
        route = dstar_route(self.cost, self.g, start_index, self.goal)
        if not route.size:
            raise RuntimeError("D* Lite: the stored costs-to-goal do not lead to the goal")
        return [divmod(int(index), self.cols) for index in route]


PLANNERS = {"astar": AStar, "dstar_lite": DStarLite}
