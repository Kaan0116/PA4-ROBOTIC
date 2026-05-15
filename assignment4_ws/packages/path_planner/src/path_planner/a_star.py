import heapq
import numpy as np


def heuristic(a, b):
    """Octile distance for 8-connected grid."""
    dx = abs(a[0] - b[0])
    dy = abs(a[1] - b[1])
    return max(dx, dy) + (np.sqrt(2) - 1) * min(dx, dy)


def a_star_search(grid, start, goal):
    """
    grid  : 2-D numpy array  (0 = free, 1 = occupied)
    start : (row, col)
    goal  : (row, col)
    Returns list of (row, col) from start to goal, or None if unreachable.
    """
    rows, cols = grid.shape

    if grid[goal[0], goal[1]] == 1:
        return None

    open_set = []
    heapq.heappush(open_set, (0.0, start))

    came_from = {}
    g = {start: 0.0}

    DIRS = [(-1, -1), (-1, 0), (-1, 1),
            (0,  -1),          (0,  1),
            (1,  -1),  (1, 0), (1,  1)]

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            path = []
            while current in came_from:
                path.append(current)
                current = came_from[current]
            path.append(start)
            return path[::-1]

        for dr, dc in DIRS:
            nb = (current[0] + dr, current[1] + dc)
            if not (0 <= nb[0] < rows and 0 <= nb[1] < cols):
                continue
            if grid[nb[0], nb[1]] == 1:
                continue

            move_cost = np.sqrt(2) if (dr != 0 and dc != 0) else 1.0
            tentative_g = g[current] + move_cost

            if tentative_g < g.get(nb, float('inf')):
                came_from[nb] = current
                g[nb] = tentative_g
                f = tentative_g + heuristic(nb, goal)
                heapq.heappush(open_set, (f, nb))

    return None
