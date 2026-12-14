"""Your code for the Robot branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.
Grids are indexed ``occ[i, j]`` with ``i`` along x and ``j`` along y (see ``world.GridSpec``).

TODO 1  fk_2link, ik_2link                 arm kinematics (2 revolute joints)
TODO 2  inflate_grid, scan_to_grid         occupancy grid from a LiDAR scan
TODO 3  astar                              grid planner, 8-connected
TODO 4  rrt_star                           sampling planner
TODO 5  shortcut, path_curvature           smoothing and the curvature it leaves
TODO 6  pure_pursuit                       steering law for a unicycle
TODO 7  navigate                           closed loop: follow a path until goal / contact / timeout
Bonus   navigate_replan                    plan on your own LiDAR map and replan while driving
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .world import DT, ROBOT_RADIUS, W_MAX, GridSpec, lidar_scan, resample, unicycle_step, wrap

__all__ = ["fk_2link", "ik_2link", "inflate_grid", "scan_to_grid", "astar", "rrt_star", "shortcut",
           "path_curvature", "pure_pursuit", "navigate", "navigate_replan"]


# ============================================================================ TODO 1 · arm kinematics
def fk_2link(q, l1: float = 0.4, l2: float = 0.3) -> np.ndarray:
    """Forward kinematics of a planar arm with two revolute joints, base at the origin.

    Args:
        q: Joint angles ``(q1, q2)``; ``q2`` is measured relative to link 1.
        l1, l2: Link lengths (m).

    Returns:
        End-effector position ``array([x, y])``.
    """
    # BEGIN TODO 1
    q1, q2 = q
    return np.array([l1 * math.cos(q1) + l2 * math.cos(q1 + q2),
                     l1 * math.sin(q1) + l2 * math.sin(q1 + q2)])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    cos_q2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if abs(cos_q2) > 1.0 + 1e-12:
        return None
    q2 = math.acos(max(-1.0, min(1.0, cos_q2)))
    if elbow_up:
        q2 = -q2
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return wrap([q1, q2])
    # END TODO 1


# ============================================================================ TODO 2 · occupancy grid
def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    occ = np.asarray(occ, dtype=bool)
    grown = occ.copy()
    if radius <= 0 or not occ.any():
        return grown
    radius_cells = radius / res
    limit = math.floor(radius_cells + 1e-12)
    nx, ny = occ.shape
    for di in range(-min(limit, nx - 1), min(limit, nx - 1) + 1):
        for dj in range(-min(limit, ny - 1), min(limit, ny - 1) + 1):
            if di * di + dj * dj > radius_cells ** 2 + 1e-12:
                continue
            src_i = slice(max(0, -di), min(nx, nx - di))
            src_j = slice(max(0, -dj), min(ny, ny - dj))
            dst_i = slice(max(0, di), min(nx, nx + di))
            dst_j = slice(max(0, dj), min(ny, ny + dj))
            grown[dst_i, dst_j] |= occ[src_i, src_j]
    return grown
    # END TODO 2


def scan_to_grid(ranges, angles, pose, spec: GridSpec, max_range: float = 6.0, inflate: float = 0.0, occ=None):
    """Mark the end point of every beam that hit something (``range < max_range``) as occupied, then inflate.

    Args:
        ranges, angles: From ``world.lidar_scan`` (angles relative to the robot heading).
        pose: Robot pose ``(x, y, yaw)`` at the time of the scan.
        spec: Grid geometry; end points outside the grid are ignored.
        inflate: Inflation radius (m) applied with ``inflate_grid``.
        occ: Optional existing grid (hits before inflation) to add to; it is not modified.

    Returns:
        ``(hits, occ_inflated)``: the raw hit grid (use it as ``occ`` for the next scan) and the inflated grid.
    """
    # BEGIN TODO 2
    hits = np.zeros(spec.shape, dtype=bool) if occ is None else np.array(occ, dtype=bool, copy=True)
    ranges, angles = np.asarray(ranges), np.asarray(angles)
    returned = (ranges >= 0) & (ranges < max_range) & np.isfinite(angles)
    heading = angles[returned] + pose[2]
    ends = np.asarray(pose[:2]) + ranges[returned, None] * np.c_[np.cos(heading), np.sin(heading)]
    cells = np.floor((ends - [spec.x0, spec.y0]) / spec.res).astype(int)
    inside = np.all((cells >= 0) & (cells < spec.shape), axis=1)
    hits[tuple(cells[inside].T)] = True
    return hits, inflate_grid(hits, spec.res, inflate)
    # END TODO 2


# ============================================================================ TODO 3 · A*
def astar(occ, start, goal):
    """A* on an 8-connected grid.

    Moves cost 1 (straight) or sqrt(2) (diagonal); a diagonal move is allowed only if both side cells are free
    (no corner cutting). Use an admissible heuristic (octile or Euclidean distance).

    Args:
        occ: Bool grid, ``True`` = blocked.
        start, goal: Cells ``(i, j)``.

    Returns:
        ``(path, n_expanded)``: list of cells from start to goal inclusive (``None`` if no path or if start/goal
        is blocked or outside the grid) and the number of cells popped from the open list.
    """
    # BEGIN TODO 3
    occ = np.asarray(occ, dtype=bool)
    nx, ny = occ.shape
    start, goal = tuple(start), tuple(goal)

    def free(i, j):
        return 0 <= i < nx and 0 <= j < ny and not occ[i, j]

    if not free(*start) or not free(*goal):
        return None, 0
    diagonal = math.sqrt(2)
    moves = [(di, dj, diagonal if di and dj else 1.0)
             for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]

    def heuristic(cell):
        dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        return max(dx, dy) + (diagonal - 1.0) * min(dx, dy)

    frontier = [(heuristic(start), 0.0, start)]
    costs = {start: 0.0}
    parent = {}
    expanded = 0
    while frontier:
        _, negative_cost, cell = heapq.heappop(frontier)
        cost = -negative_cost
        if cost != costs[cell]:
            continue
        expanded += 1
        if cell == goal:
            path = [cell]
            while cell != start:
                cell = parent[cell]
                path.append(cell)
            return path[::-1], expanded
        i, j = cell
        for di, dj, edge_cost in moves:
            neighbor = i + di, j + dj
            if not free(*neighbor) or (di and dj and not (free(i + di, j) and free(i, j + dj))):
                continue
            candidate = cost + edge_cost
            if candidate + 1e-12 < costs.get(neighbor, math.inf):
                costs[neighbor] = candidate
                parent[neighbor] = cell
                heapq.heappush(frontier, (candidate + heuristic(neighbor), -candidate, neighbor))
    return None, expanded
    # END TODO 3


# ============================================================================ TODO 4 · RRT*
def rrt_star(is_free, start, goal, bounds, rng, n_iter: int = 1500, step: float = 0.5, radius: float = 1.0,
             goal_bias: float = 0.1, goal_tol: float = 0.3):
    """RRT* in the plane.

    Each iteration: sample a point (the goal with probability ``goal_bias``, else uniform in ``bounds``), steer
    from the nearest node at most ``step`` m towards it, and if ``is_free(nearest, new)``:
    choose the parent among the nodes within ``radius`` that gives the lowest cost-to-come through a free segment,
    then rewire those neighbours through the new node when that lowers their cost.
    Keep iterating after the goal is first reached (that is what makes it RRT*, not RRT).

    Args:
        is_free: ``is_free(a, b) -> bool`` for the straight segment ``a -> b``.
        start, goal: ``(x, y)``.
        bounds: ``(xmin, ymin, xmax, ymax)``.
        rng: ``np.random.Generator`` (use only this for randomness).
        goal_tol: A node within this distance of the goal with a free segment to it can finish the path.

    Returns:
        ``(path, info)``: ``path`` is an ``(N, 2)`` array from start to exactly ``goal`` (``None`` if not found);
        ``info = {"n_nodes": int, "cost": float (path length, inf if none), "first_iter": int or None}``
        where ``first_iter`` is the iteration at which the goal was first reached.
    """
    # BEGIN TODO 4
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    if np.array_equal(start, goal) and is_free(start, goal):
        return start[None, :], {"n_nodes": 1, "cost": 0.0, "first_iter": 0}

    points = np.empty((n_iter + 1, 2))
    costs = np.empty(n_iter + 1)
    points[0], costs[0] = start, 0.0
    parents = [-1]
    children = [set()]
    goal_edges = {}
    first_iter = None
    start_to_goal = math.dist(start, goal)
    if start_to_goal <= goal_tol and is_free(start, goal):
        goal_edges[0] = start_to_goal
        first_iter = 0

    xmin, ymin, xmax, ymax = bounds
    for iteration in range(n_iter):
        n_nodes = len(parents)
        sample = goal if rng.random() < goal_bias else rng.uniform((xmin, ymin), (xmax, ymax))
        offsets = sample - points[:n_nodes]
        nearest = int(np.argmin(np.einsum("ij,ij->i", offsets, offsets)))
        distance = math.hypot(*offsets[nearest])
        if distance <= 1e-12:
            continue
        new = sample if distance <= step else points[nearest] + offsets[nearest] * (step / distance)
        if not is_free(points[nearest], new):
            continue

        distances = np.linalg.norm(points[:n_nodes] - new, axis=1)
        if distances.min() <= 1e-12:
            continue
        neighbors = np.flatnonzero(distances <= radius)
        best_parent = nearest
        best_cost = costs[nearest] + distances[nearest]
        via = costs[neighbors] + distances[neighbors]
        for index in np.argsort(via, kind="stable"):
            if via[index] + 1e-12 >= best_cost:
                break
            neighbor = int(neighbors[index])
            if is_free(points[neighbor], new):
                best_parent, best_cost = neighbor, via[index]
                break

        points[n_nodes], costs[n_nodes] = new, best_cost
        parents.append(best_parent)
        children.append(set())
        children[best_parent].add(n_nodes)
        for neighbor in neighbors:
            candidate = best_cost + distances[neighbor]
            if candidate + 1e-12 >= costs[neighbor] or not is_free(new, points[neighbor]):
                continue
            children[parents[neighbor]].remove(neighbor)
            parents[neighbor] = n_nodes
            children[n_nodes].add(neighbor)
            # Rewiring lowers the cost for the entire subtree.
            saving = costs[neighbor] - candidate
            pending = [neighbor]
            while pending:
                node = pending.pop()
                costs[node] -= saving
                pending.extend(children[node])

        remaining = math.dist(new, goal)
        if remaining <= goal_tol and is_free(new, goal):
            goal_edges[n_nodes] = remaining
            if first_iter is None:
                first_iter = iteration

    info = {"n_nodes": len(parents), "cost": math.inf, "first_iter": first_iter}
    if not goal_edges:
        return None, info
    finish = min(goal_edges, key=lambda node: costs[node] + goal_edges[node])
    info["cost"] = float(costs[finish] + goal_edges[finish])
    path = [] if np.array_equal(points[finish], goal) else [goal]
    while finish != -1:
        path.append(points[finish])
        finish = parents[finish]
    return np.array(path[::-1]), info
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    path = np.array(path, dtype=float, copy=True)
    for _ in range(n_iter):
        if len(path) <= 2:
            break
        i, j = sorted(rng.choice(len(path), size=2, replace=False))
        if j > i + 1 and is_free(path[i], path[j]):
            path = np.concatenate((path[:i + 1], path[j:]))
    return path
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    if len(path) < 2:
        return np.empty(0)
    path = resample(path, spacing)
    ab, bc = path[1:-1] - path[:-2], path[2:] - path[1:-1]
    denom = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ab + bc, axis=1)
    signed_twice_area = ab[:, 0] * bc[:, 1] - ab[:, 1] * bc[:, 0]
    return np.divide(2 * signed_twice_area, denom, out=np.zeros_like(denom), where=denom > 0)
    # END TODO 5


# ============================================================================ TODO 6 · pure pursuit
def pure_pursuit(pose, path, idx: int, lookahead: float, v_ref: float = 0.6, w_max: float = W_MAX):
    """Pure pursuit for a unicycle.

    1. Move ``idx`` forward (never backward) to the path point closest to the robot, searching only a short
       window ahead (at most ``2 * lookahead`` m of path) so a path that comes back near itself is not skipped.
    2. Target = first path point at least ``lookahead`` m from the robot, searching forward from ``idx``;
       if none is that far, the last point.
    3. ``alpha`` = bearing of the target in the robot frame. If ``|alpha| > pi/2`` turn in place:
       ``v = 0, w = w_max * sign(alpha)``. Otherwise ``w = 2 v_ref sin(alpha) / L`` with ``L`` the distance to the
       target; if ``|w| > w_max`` clip it and lower ``v`` so the turning radius stays the same.

    Args:
        pose: ``(x, y, yaw)``.
        path: ``(N, 2)`` points, densely spaced (use ``world.resample``).

    Returns:
        ``(v, w, idx, target)``.
    """
    # BEGIN TODO 6
    path = np.asarray(path, dtype=float)
    pos = pose[:2]
    end, arc = idx, 0.0
    while end + 1 < len(path):
        arc += math.dist(path[end], path[end + 1])
        if arc > 2 * lookahead + 1e-12:
            break
        end += 1
    offsets = path[idx:] - pos
    distances = np.einsum("ij,ij->i", offsets, offsets)
    advance = int(np.argmin(distances[:end - idx + 1]))
    idx += advance
    eligible = np.flatnonzero(distances[advance:] >= lookahead ** 2)
    target_idx = idx + int(eligible[0]) if len(eligible) else len(path) - 1
    dx, dy = path[target_idx] - pos
    target = path[target_idx]
    length = math.hypot(dx, dy)
    if length <= 1e-12:
        return 0.0, 0.0, idx, target
    alpha = float(wrap(math.atan2(dy, dx) - pose[2]))
    if abs(alpha) > math.pi / 2:
        return 0.0, math.copysign(w_max, alpha), idx, target
    turn_rate = 2 * v_ref * math.sin(alpha) / length
    if abs(turn_rate) > w_max:
        return v_ref * w_max / abs(turn_rate), math.copysign(w_max, turn_rate), idx, target
    return v_ref, turn_rate, idx, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
def _follow_step(state, path, idx, lookahead, v_ref, goal_distance):
    speed = v_ref
    if goal_distance < lookahead:
        speed = min(v_ref, max(0.1, v_ref * goal_distance / lookahead))
    v, w, idx, _ = pure_pursuit(state[:3], path, idx, lookahead, speed)
    return unicycle_step(state, v, w), idx


def navigate(world, path, lookahead: float = 0.6, v_ref: float = 0.6, max_time: float = 60.0, goal_tol: float = 0.15,
             start_pose=None):
    """Follow ``path`` with ``pure_pursuit`` on the simulated robot until one of:

    * ``"goal"``: the robot centre is within ``goal_tol`` of the last path point,
    * ``"collision"``: ``world.collides(xy)`` after a step (stop there),
    * ``"timeout"``: ``max_time`` seconds elapsed.

    Steps: resample the path every 0.05 m; state ``[x, y, yaw, v, w]`` starts at ``start_pose`` (default
    ``world.start``) at rest; each step call ``pure_pursuit`` then ``unicycle_step`` from ``world.py`` (time step ``DT``).
    Within ``lookahead`` of the goal, scale ``v_ref`` by ``distance / lookahead`` (but at least 0.1 m/s) so the
    robot does not overshoot.

    Returns:
        ``{"status": str, "time": float, "traj": (T+1, 5) array of states including the start}``.
    """
    # BEGIN TODO 7
    path = resample(path, 0.05)
    state = np.array([*(world.start if start_pose is None else start_pose), 0.0, 0.0])
    traj = [state]
    idx = 0
    status = "timeout"
    max_steps = math.floor(max_time / DT + 1e-9)
    for step in range(max_steps + 1):
        if world.collides(state[:2]):
            status = "collision"
            break
        goal_distance = math.dist(state[:2], path[-1])
        if goal_distance <= goal_tol:
            status = "goal"
            break
        if step == max_steps:
            break
        state, idx = _follow_step(state, path, idx, lookahead, v_ref, goal_distance)
        traj.append(state)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj)}
    # END TODO 7


# ============================================================================ Bonus · plan on your own map
def navigate_replan(world, lookahead: float = 0.6, v_ref: float = 0.6, res: float = 0.05,
                    inflate: float = ROBOT_RADIUS + 0.05, noise_std: float = 0.0, replan_every: float = 1.0,
                    max_time: float = 90.0, goal_tol: float = 0.15, seed: int = 0, n_beams: int = 180):
    """Drive from ``world.start`` to ``world.goal`` WITHOUT the prior map: the robot starts with an empty grid
    (unknown = free), scans with ``lidar_scan(world, pose, n_beams, noise_std=noise_std, rng=...)``, adds the hits
    with your ``scan_to_grid``, plans with your ``astar`` on the inflated grid and follows with ``pure_pursuit``.
    Every ``replan_every`` seconds it scans again and replans from where it is. If the robot's own cell or the goal
    cell becomes blocked in the inflated grid, clear a disc of ``inflate`` around it before planning.

    Returns:
        ``{"status": "goal"|"collision"|"timeout"|"no_path", "time", "traj", "n_replans", "map_hits": int}``.
    """
    # BEGIN BONUS
    xmin, ymin, xmax, ymax = world.bounds
    spec = GridSpec(xmin, ymin, res, math.ceil((xmax - xmin) / res), math.ceil((ymax - ymin) / res))
    hits = np.zeros(spec.shape, dtype=bool)
    goal = np.asarray(world.goal)
    goal_cell = spec.to_cell(goal)
    rng = np.random.default_rng(seed)
    state = np.array([*world.start, 0.0, 0.0])
    traj = [state]
    scan_steps = max(1, math.ceil(replan_every / DT - 1e-9))
    max_steps = math.floor(max_time / DT + 1e-9)
    n_replans = 0
    status = "timeout"
    for step in range(max_steps + 1):
        if world.collides(state[:2]):
            status = "collision"
            break
        goal_distance = math.dist(state[:2], goal)
        if goal_distance <= goal_tol:
            status = "goal"
            break
        if step == max_steps:
            break
        if step % scan_steps == 0:
            ranges, angles = lidar_scan(world, state[:3], n_beams, noise_std=noise_std, rng=rng)
            hits, occ = scan_to_grid(ranges, angles, state[:3], spec, inflate=inflate, occ=hits)
            start_cell = spec.to_cell(state[:2])
            for i, j in (start_cell, goal_cell):
                if spec.inside((i, j)) and occ[i, j]:
                    reach = math.floor(inflate / res + 1e-12)
                    ix = slice(max(0, i - reach), min(spec.nx, i + reach + 1))
                    iy = slice(max(0, j - reach), min(spec.ny, j + reach + 1))
                    dx, dy = np.ogrid[ix, iy]
                    occ[ix, iy] &= ((dx - i) ** 2 + (dy - j) ** 2) * res ** 2 > inflate ** 2 + 1e-12
            cells, _ = astar(occ, start_cell, goal_cell)
            n_replans += 1
            if cells is None:
                status = "no_path"
                break
            interior = spec.to_xy(np.asarray(cells)[1:-1])
            path = resample(np.vstack((state[:2], interior, goal)), 0.05)
            idx = 0

        state, idx = _follow_step(state, path, idx, lookahead, v_ref, goal_distance)
        traj.append(state)
    return {"status": status, "time": (len(traj) - 1) * DT, "traj": np.array(traj),
            "n_replans": n_replans, "map_hits": int(hits.sum())}
    # END BONUS
