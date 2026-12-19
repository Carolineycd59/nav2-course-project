"""Static-map route cost for M7 v2 (pure Python, no ROS calls).

The map path is supplied explicitly via ``NJNU_ROUTE_MAP`` (or an argument).
If the map is missing/unreadable or any required path is infeasible, callers
fall back to v1 and record the reason; a fallback result is never reported as v2.
"""
from __future__ import annotations

import heapq
import math
import os
from dataclasses import dataclass

import numpy as np
import yaml
from PIL import Image

# Effective controller for M7 formal runs: navfn_dijkstra + dwb.
# Sources: config/nav2_base.yaml (robot_radius: 0.22) and
#          config/controllers/dwb.yaml (max_vel_x: 0.32, max_vel_theta: 1.2).
ROBOT_RADIUS = 0.22
LINEAR_SPEED = 0.32
ANGULAR_SPEED = 1.2
TANGENT_LEN = 0.30


class RouteCostError(RuntimeError):
    pass


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class CostModel:
    nodes: tuple
    objective: str
    map_path: str
    resolution: float
    radius: float
    linear_speed: float
    angular_speed: float
    path_lengths: list
    costs: list
    paths: list
    planning_time_sec: float
    expanded_cells: int


class StaticMap:
    def __init__(self, yaml_path):
        self.yaml_path = str(yaml_path)
        with open(yaml_path, encoding="utf-8") as stream:
            meta = yaml.safe_load(stream)
        self.res = float(meta["resolution"])
        origin = meta.get("origin", [0.0, 0.0, 0.0])
        self.ox, self.oy = float(origin[0]), float(origin[1])
        self.oyaw = float(origin[2]) if len(origin) > 2 else 0.0
        img_path = meta["image"]
        if not os.path.isabs(img_path):
            img_path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), img_path)
        img = np.asarray(Image.open(img_path).convert("L"), dtype=float) / 255.0
        negate = int(meta.get("negate", 0))
        occ = img if negate else 1.0 - img
        self.occ_thresh = float(meta.get("occupied_thresh", 0.65))
        self.free_thresh = float(meta.get("free_thresh", 0.196))
        self.occupied = occ > self.occ_thresh
        self.free = occ < self.free_thresh
        self.unknown = ~(self.occupied | self.free)
        self.h, self.w = self.occupied.shape

    def inflate(self, radius):
        """Return bool grid where obstacles/unknown plus radius are blocked."""
        base = self.occupied | self.unknown
        r = int(math.ceil(radius / self.res))
        if r <= 0:
            return base.copy()
        out = base.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= (radius / self.res) ** 2:
                    shifted = np.zeros_like(base)
                    ys0, ys1 = max(0, dy), min(self.h, self.h + dy)
                    xs0, xs1 = max(0, dx), min(self.w, self.w + dx)
                    yd0, yd1 = max(0, -dy), min(self.h, self.h - dy)
                    xd0, xd1 = max(0, -dx), min(self.w, self.w - dx)
                    shifted[yd0:yd1, xd0:xd1] = base[ys0:ys1, xs0:xs1]
                    out |= shifted
        return out

    def world_to_cell(self, x, y):
        dx, dy = float(x) - self.ox, float(y) - self.oy
        c, s = math.cos(-self.oyaw), math.sin(-self.oyaw)
        xr, yr = c * dx - s * dy, s * dx + c * dy
        col = int(math.floor(xr / self.res))
        row = self.h - 1 - int(math.floor(yr / self.res))
        return row, col

    def cell_to_world(self, row, col):
        xr = (col + 0.5) * self.res
        yr = (self.h - 1 - row + 0.5) * self.res
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        return self.ox + c * xr - s * yr, self.oy + s * xr + c * yr

    def in_bounds(self, row, col):
        return 0 <= row < self.h and 0 <= col < self.w


def astar_points(smap: StaticMap, blocked, start, goal):
    """8-neighbour A* on the inflated static map; no corner cutting."""
    sr, sc = smap.world_to_cell(*start)
    gr, gc = smap.world_to_cell(*goal)
    if not smap.in_bounds(sr, sc) or not smap.in_bounds(gr, gc):
        raise RouteCostError(f"out_of_bounds: start=({start[0]:.3f},{start[1]:.3f}) goal=({goal[0]:.3f},{goal[1]:.3f})")
    if blocked[sr, sc]:
        raise RouteCostError(f"start_blocked: ({start[0]:.3f},{start[1]:.3f})")
    if blocked[gr, gc]:
        raise RouteCostError(f"goal_blocked: ({goal[0]:.3f},{goal[1]:.3f})")
    # heuristic in metres, converted to cells by 1/res (unit cost = res)
    h0 = math.hypot(gr - sr, gc - sc)
    open_heap = [(h0, 0.0, sr, sc)]
    gscore = {(sr, sc): 0.0}
    came = {}
    expanded = 0
    while open_heap:
        _, g, r, c = heapq.heappop(open_heap)
        if g > gscore.get((r, c), 1e18) + 1e-12:
            continue
        expanded += 1
        if (r, c) == (gr, gc):
            cells = [(r, c)]
            while cells[-1] in came:
                cells.append(came[cells[-1]])
            cells.reverse()
            pts = [smap.cell_to_world(rr, cc) for rr, cc in cells]
            if len(pts) == 1:
                pts.append(pts[0])
            pts[0] = (float(start[0]), float(start[1]))
            pts[-1] = (float(goal[0]), float(goal[1]))
            return pts, expanded
        for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nr, nc = r + dr, c + dc
            if not smap.in_bounds(nr, nc) or blocked[nr, nc]:
                continue
            if dr and dc:
                # no diagonal squeeze through a blocked orthogonal corner
                if blocked[r + dr, c] or blocked[r, c + dc]:
                    continue
                step = math.sqrt(2.0)
            else:
                step = 1.0
            ng = g + step
            if ng < gscore.get((nr, nc), 1e18):
                gscore[(nr, nc)] = ng
                came[(nr, nc)] = (r, c)
                heur = math.hypot(gr - nr, gc - nc)
                heapq.heappush(open_heap, (ng + heur, ng, nr, nc))
    raise RouteCostError(f"disconnected: no path from ({start[0]:.3f},{start[1]:.3f}) to ({goal[0]:.3f},{goal[1]:.3f})")


def polyline_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


def tangent_start(pts, dist=TANGENT_LEN):
    if len(pts) < 2:
        return None
    x0, y0 = pts[0]
    acc = 0.0
    for a, b in zip(pts, pts[1:]):
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-12:
            continue
        if acc + seg >= dist:
            t = (dist - acc) / seg
            tx, ty = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            return math.atan2(ty - y0, tx - x0)
        acc += seg
    return math.atan2(pts[-1][1] - y0, pts[-1][0] - x0)


def tangent_end(pts, dist=TANGENT_LEN):
    if len(pts) < 2:
        return None
    x1, y1 = pts[-1]
    acc = 0.0
    for a, b in zip(reversed(pts[:-1]), reversed(pts[1:])):
        # a is earlier than b; direction of travel at end is b - a
        seg = math.hypot(b[0] - a[0], b[1] - a[1])
        if seg < 1e-12:
            continue
        if acc + seg >= dist:
            t = (dist - acc) / seg
            tx, ty = b[0] - t * (b[0] - a[0]), b[1] - t * (b[1] - a[1])
            return math.atan2(y1 - ty, x1 - tx)
        acc += seg
    return math.atan2(y1 - pts[0][1], x1 - pts[0][0])


def _yaw(p):
    return float(getattr(p, "yaw", 0.0) or 0.0)


def build_cost_model(home, points, objective, map_yaml=None, radius=ROBOT_RADIUS,
                     linear_speed=LINEAR_SPEED, angular_speed=ANGULAR_SPEED):
    import time
    t0 = time.perf_counter()
    map_yaml = map_yaml or os.environ.get("NJNU_ROUTE_MAP")
    if not map_yaml:
        raise RouteCostError("map_not_set: NJNU_ROUTE_MAP is not set")
    if not os.path.isfile(map_yaml):
        raise RouteCostError(f"map_missing: {map_yaml}")
    try:
        smap = StaticMap(map_yaml)
    except Exception as exc:
        raise RouteCostError(f"map_invalid: {exc}") from exc
    if not (0 <= radius and min(linear_speed, angular_speed, smap.res) > 0):
        raise RouteCostError("invalid radius, speed or resolution")
    blocked = smap.inflate(radius)
    nodes = [home] + list(points)
    n = len(nodes)
    paths = [[None] * n for _ in range(n)]
    lengths = [[0.0] * n for _ in range(n)]
    expanded_total = 0
    for i in range(n):
        for j in range(i + 1, n):
            p, exp = astar_points(smap, blocked, (nodes[i].x, nodes[i].y), (nodes[j].x, nodes[j].y))
            expanded_total += exp
            l = polyline_length(p)
            paths[i][j] = p
            paths[j][i] = list(reversed(p))
            lengths[i][j] = lengths[j][i] = l
    costs = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i == j:
                continue
            L = lengths[i][j]
            if objective == "time":
                if L <= 1e-12:
                    costs[i][j] = abs(wrap(_yaw(nodes[j]) - _yaw(nodes[i]))) / angular_speed
                else:
                    sd = tangent_start(paths[i][j])
                    ed = tangent_end(paths[i][j])
                    turn = abs(wrap(sd - _yaw(nodes[i]))) + abs(wrap(_yaw(nodes[j]) - ed))
                    costs[i][j] = L / linear_speed + turn / angular_speed
            else:
                costs[i][j] = L
    return CostModel(nodes=tuple(nodes), objective=objective, map_path=map_yaml, resolution=smap.res,
                     radius=radius, linear_speed=linear_speed, angular_speed=angular_speed,
                     path_lengths=lengths, costs=costs, paths=paths,
                     planning_time_sec=time.perf_counter() - t0, expanded_cells=expanded_total)


def tour_cost(model: CostModel, order):
    """Directed closed-tour cost HOME -> order -> HOME.

    ``order`` is a list of point objects (or indices already offset by +1).
    """
    if order and isinstance(order[0], int):
        idx = list(order)
    else:
        idx = [model.nodes.index(p) for p in order]
    seq = [0] + idx + [0]
    return sum(model.costs[a][b] for a, b in zip(seq, seq[1:]))


def optimize_with_model(model: CostModel, points, v1_order=None):
    """Nearest-neighbor + 2-opt with the directed static-map cost."""
    n = len(points)
    if n <= 2:
        order = list(points)
        return order, {"method": "trivial", "cost": tour_cost(model, order)}
    # nearest neighbour using directed C; stable tie by name then index
    remaining = list(range(1, n + 1))
    seq = []
    cur = 0
    while remaining:
        nxt = min(remaining, key=lambda idx: (model.costs[cur][idx], str(getattr(points[idx - 1], "name", "")), idx))
        seq.append(nxt)
        remaining.remove(nxt)
        cur = nxt
    def cseq(indices):
        s = [0] + list(indices) + [0]
        return sum(model.costs[a][b] for a, b in zip(s, s[1:]))
    best = list(seq)
    best_c = cseq(best)
    improved = True
    while improved:
        improved = False
        for i in range(len(best) - 1):
            for j in range(i + 1, len(best)):
                cand = best[:i] + list(reversed(best[i:j + 1])) + best[j + 1:]
                cc = cseq(cand)
                if cc + 1e-12 < best_c:
                    best, best_c, improved = cand, cc, True
    options = [('given', list(range(1, n + 1)))]
    if v1_order is not None:
        options.append(('chord', [model.nodes.index(p) for p in v1_order]))
    options.append(('map_nn2opt', best))
    which, ordered = min(options, key=lambda item: cseq(item[1]))
    return [points[k-1] for k in ordered], {
        'method': which, 'indices': ordered, 'cost': cseq(ordered),
        'candidates': {name: cseq(idx) for name, idx in options},
    }
