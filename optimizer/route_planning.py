"""
route_planning.py
=================
Low-level pathfinding + vehicle-routing heuristic for the drone fleet simulator.

Responsibilities
----------------
* Rasterise no-fly zones onto a grid and find obstacle-free paths with A*.
* Smooth raw grid paths (string-pulling) and cache pair-wise paths.
* Build all-pairs distance / polyline matrices over (depot + tasks).
* Solve a small TSP-style route per drone (nearest-neighbour + 2-opt).

All coordinates are "world units" in a 0..WORLD_W x 0..WORLD_H box.
"""

import heapq
import math

# ----------------------------------------------------------------------------
# World / grid configuration
# ----------------------------------------------------------------------------
WORLD_W = 100
WORLD_H = 100
CELL = 2                      # grid cell size (world units)
COLS = int(WORLD_W / CELL)    # 50
ROWS = int(WORLD_H / CELL)    # 50
CLEARANCE = 2.5               # safety padding kept around every no-fly zone
SQRT2 = math.sqrt(2)

INF = float("inf")


# ----------------------------------------------------------------------------
# Geometry helpers
# ----------------------------------------------------------------------------
def in_zone(x, y, zone, clearance=0.0):
    """True if point (x, y) lies inside `zone` inflated by `clearance`."""
    if zone["type"] == "circle":
        return math.hypot(x - zone["x"], y - zone["y"]) <= zone["r"] + clearance
    # rectangle: {x, y, w, h}
    return (x >= zone["x"] - clearance and x <= zone["x"] + zone["w"] + clearance and
            y >= zone["y"] - clearance and y <= zone["y"] + zone["h"] + clearance)


def point_in_any_zone(x, y, zones, clearance=0.0):
    return any(in_zone(x, y, z, clearance) for z in zones)


def snap_cell(v):
    """Snap a world coordinate to the nearest grid-cell index."""
    c = round(v / CELL - 0.5)
    return max(0, min(COLS - 1, int(c)))


def build_blocked(zones):
    """Return a ROWS x COLS grid where 1 marks a blocked (no-fly) cell."""
    blocked = [[0] * COLS for _ in range(ROWS)]
    for z in zones:
        for cy in range(ROWS):
            wy = (cy + 0.5) * CELL
            row = blocked[cy]
            for cx in range(COLS):
                wx = (cx + 0.5) * CELL
                if in_zone(wx, wy, z, CLEARANCE):
                    row[cx] = 1
    return blocked


# ----------------------------------------------------------------------------
# A* on the raster grid (8-connected, no corner cutting)
# ----------------------------------------------------------------------------
def _octile(dx, dy):
    a, b = abs(dx), abs(dy)
    return (a - b) + SQRT2 * b if a > b else (b - a) + SQRT2 * a


_DIRS = [
    (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
    (1, 1, SQRT2), (1, -1, SQRT2), (-1, 1, SQRT2), (-1, -1, SQRT2),
]


def astar(sc, sr, gc, gr, blocked):
    """A* from cell (sc, sr) to (gc, gr). Returns a list of (cx, cy) cells or None."""
    g = [[INF] * COLS for _ in range(ROWS)]
    came = [[-1] * COLS for _ in range(ROWS)]
    closed = [[False] * COLS for _ in range(ROWS)]

    g[sr][sc] = 0.0
    heap = [( _octile(sc - gc, sr - gr), sr, sc)]
    found = (sr == sc and gr == gc)

    while heap:
        _, cy, cx = heapq.heappop(heap)
        if closed[cy][cx]:
            continue
        closed[cy][cx] = True

        if cx == gc and cy == gr:
            found = True
            break

        base = g[cy][cx]
        for dx, dy, w in _DIRS:
            nx, ny = cx + dx, cy + dy
            if nx < 0 or ny < 0 or nx >= COLS or ny >= ROWS:
                continue
            if blocked[ny][nx]:
                continue
            if dx and dy:                      # forbid diagonal corner cutting
                if blocked[cy][nx] or blocked[ny][cx]:
                    continue
            ng = base + w
            if ng < g[ny][nx]:
                g[ny][nx] = ng
                came[ny][nx] = cy * COLS + cx
                heapq.heappush(heap, (ng + _octile(nx - gc, ny - gr), ny, nx))

    if not found:
        return None

    # reconstruct path
    cells = []
    cy, cx = gr, gc
    while True:
        cells.append((cx, cy))
        prev = came[cy][cx]
        if prev == -1:
            break
        cy, cx = divmod(prev, COLS)
    cells.reverse()
    return cells


# ----------------------------------------------------------------------------
# Path smoothing (string pulling) + caching
# ----------------------------------------------------------------------------
def line_of_sight(a, b, zones):
    ax, ay = a
    bx, by = b
    d = math.hypot(bx - ax, by - ay)
    steps = max(2, int(math.ceil(d / (CELL * 0.5))))
    for i in range(steps + 1):
        x = ax + (bx - ax) * i / steps
        y = ay + (by - ay) * i / steps
        if point_in_any_zone(x, y, zones, CLEARANCE):
            return False
    return True


def smooth_path(pts, zones):
    """Greedy line-of-sight shortcutting of a polyline."""
    if len(pts) <= 2:
        return pts
    out = [pts[0]]
    i, n = 0, len(pts)
    while i < n - 1:
        j = n - 1
        while j > i + 1 and not line_of_sight(pts[i], pts[j], zones):
            j -= 1
        out.append(pts[j])
        i = j
    return out


def get_path(ax, ay, bx, by, blocked, zones, cache):
    """Shortest smoothed path between two world points. Cached by grid cells.

    Returns {'dist': float, 'pts': [(x, y), ...] | None}.
    """
    key = (snap_cell(ax), snap_cell(ay), snap_cell(bx), snap_cell(by))
    if key in cache:
        return cache[key]

    cells = astar(key[0], key[1], key[2], key[3], blocked)
    if cells is None:
        res = {"dist": INF, "pts": None}
    else:
        pts = [((cx + 0.5) * CELL, (cy + 0.5) * CELL) for cx, cy in cells]
        pts = smooth_path(pts, zones)
        pts[0] = (ax, ay)
        pts[-1] = (bx, by)
        dist = 0.0
        for i in range(1, len(pts)):
            dist += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
        res = {"dist": dist, "pts": pts}

    cache[key] = res
    return res


def build_matrices(nodes, blocked, zones, cache):
    """All-pairs distance (D) and polyline (P) matrices over `nodes`.

    Index 0 is the depot, indices 1..n-1 are tasks.
    """
    n = len(nodes)
    D = [[INF] * n for _ in range(n)]
    P = [[None] * n for _ in range(n)]
    for i in range(n):
        D[i][i] = 0.0
    for i in range(n):
        for j in range(i + 1, n):
            r = get_path(nodes[i]["x"], nodes[i]["y"],
                         nodes[j]["x"], nodes[j]["y"], blocked, zones, cache)
            D[i][j] = D[j][i] = r["dist"]
            P[i][j] = r["pts"]
            P[j][i] = list(reversed(r["pts"])) if r["pts"] else None
    return D, P


# ----------------------------------------------------------------------------
# Per-drone route optimisation (nearest-neighbour + 2-opt)
# ----------------------------------------------------------------------------
def route_length(order, D):
    total = 0.0
    for i in range(1, len(order)):
        total += D[order[i - 1]][order[i]]
    return total


def solve_route(depot_idx, task_node_idxs, D):
    """Order a drone's tasks into a closed tour depot -> ... -> depot."""
    unvisited = set(task_node_idxs)
    order = [depot_idx]
    cur = depot_idx

    # nearest-neighbour construction
    while unvisited:
        best, best_d = -1, INF
        for t in unvisited:
            d = D[cur][t]
            if d < best_d:
                best_d, best = d, t
        if best < 0:
            break
        order.append(best)
        unvisited.discard(best)
        cur = best
    order.append(depot_idx)

    length = route_length(order, D)

    # 2-opt local search
    improved, guard = True, 0
    while improved and guard < 60:
        improved = False
        guard += 1
        for i in range(1, len(order) - 2):
            for j in range(i + 1, len(order) - 1):
                a, b = order[i - 1], order[i]
                c, d = order[j], order[j + 1]
                delta = (D[a][c] + D[b][d]) - (D[a][b] + D[c][d])
                if delta < -1e-9:
                    order[i:j + 1] = reversed(order[i:j + 1])
                    length += delta
                    improved = True

    return {"order": order, "length": length}


# ----------------------------------------------------------------------------
# Helpers shared with conflict detection
# ----------------------------------------------------------------------------
def cumulative_lengths(poly):
    cum = [0.0]
    for i in range(1, len(poly)):
        cum.append(cum[-1] + math.hypot(poly[i][0] - poly[i - 1][0],
                                        poly[i][1] - poly[i - 1][1]))
    return cum


def point_at_dist(poly, cum, d):
    """Point on a polyline at arc-length `d` from the start."""
    total = cum[-1]
    if d <= 0:
        return poly[0]
    if d >= total:
        return poly[-1]
    lo, hi = 0, len(cum) - 1
    while lo < hi - 1:
        mid = (lo + hi) // 2
        if cum[mid] <= d:
            lo = mid
        else:
            hi = mid
    seg = (cum[hi] - cum[lo]) or 1e-9
    f = (d - cum[lo]) / seg
    x = poly[lo][0] + (poly[hi][0] - poly[lo][0]) * f
    y = poly[lo][1] + (poly[hi][1] - poly[lo][1]) * f
    return (x, y)
