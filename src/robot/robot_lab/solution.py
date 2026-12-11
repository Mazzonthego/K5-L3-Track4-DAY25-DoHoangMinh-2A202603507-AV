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

from .world import (DT, ROBOT_RADIUS, V_MAX, W_MAX, GridSpec, grid_segment_free, lidar_scan, resample,
                    unicycle_step, wrap)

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
    x = l1 * math.cos(q1) + l2 * math.cos(q1 + q2)
    y = l1 * math.sin(q1) + l2 * math.sin(q1 + q2)
    return np.array([x, y])
    # END TODO 1


def ik_2link(x: float, y: float, l1: float = 0.4, l2: float = 0.3, elbow_up: bool = True):
    """Analytic inverse kinematics of the same arm.

    Returns:
        ``array([q1, q2])`` that reaches ``(x, y)``, or ``None`` if the point is out of reach.
        ``elbow_up=True`` picks the solution with ``q2 <= 0`` (elbow above the line base -> target for a target on +x).
        Both angles wrapped to ``[-pi, pi)``.
    """
    # BEGIN TODO 1
    r2 = x * x + y * y
    r = math.sqrt(r2)
    if r > l1 + l2 or r < abs(l1 - l2):
        return None
    cos_q2 = (r2 - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    cos_q2 = max(-1.0, min(1.0, cos_q2))
    q2 = math.acos(cos_q2)   # in [0, pi]
    if elbow_up:
        q2 = -q2             # elbow_up picks q2 <= 0
    q1 = math.atan2(y, x) - math.atan2(l2 * math.sin(q2), l1 + l2 * math.cos(q2))
    return np.array([wrap(q1), wrap(q2)])
    # END TODO 1


def inflate_grid(occ, res: float, radius: float):
    """Grow every occupied cell by a disc of ``radius`` metres (a cell is occupied if its centre is within
    ``radius`` of an occupied cell centre). ``radius <= 0`` returns a copy."""
    # BEGIN TODO 2
    if radius <= 0:
        return np.asarray(occ, bool).copy()
    g = np.asarray(occ, bool)
    out = g.copy()
    r_cells = int(math.ceil(radius / res))
    H, W = g.shape
    for di in range(-r_cells, r_cells + 1):
        for dj in range(-r_cells, r_cells + 1):
            if di * di + dj * dj > (radius / res) ** 2 + 0.5 or (di == 0 and dj == 0):
                continue
            src = g[max(0, -di):H - max(0, di), max(0, -dj):W - max(0, dj)]
            out[max(0, di):H - max(0, -di), max(0, dj):W - max(0, -dj)] |= src
    return out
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
    x, y, yaw = pose
    hits = np.zeros(spec.shape, bool) if occ is None else np.asarray(occ, bool).copy()
    for rng_, ang in zip(ranges, angles):
        if rng_ >= max_range:
            continue
        wx = x + rng_ * math.cos(yaw + ang)
        wy = y + rng_ * math.sin(yaw + ang)
        # nearest cell (round, not floor): a point exactly on a cell boundary (e.g. 1.5 m on a 0.1 m
        # grid, where 1.5/0.1 = 14.999... in floating point) belongs to the cell it visually touches
        i = int(math.floor((wx - spec.x0) / spec.res + 0.5))
        j = int(math.floor((wy - spec.y0) / spec.res + 0.5))
        if spec.inside((i, j)):
            hits[i, j] = True
    occ_out = inflate_grid(hits, spec.res, inflate) if inflate > 0 else hits.copy()
    return hits, occ_out
    # END TODO 2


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
    nx, ny = occ.shape
    si, sj = int(start[0]), int(start[1])
    gi, gj = int(goal[0]), int(goal[1])
    if not (0 <= si < nx and 0 <= sj < ny and 0 <= gi < nx and 0 <= gj < ny):
        return None, 0
    if occ[si, sj] or occ[gi, gj]:
        return None, 0
    g_cost = {(si, sj): 0.0}
    came = {}
    open_heap = [(math.hypot(gi - si, gj - sj), 0.0, si, sj)]
    closed = set()
    n_expanded = 0
    moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
             (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)))
    while open_heap:
        _, g, i, j = heapq.heappop(open_heap)
        if (i, j) in closed:
            continue
        closed.add((i, j))
        n_expanded += 1
        if (i, j) == (gi, gj):
            path = [(i, j)]
            while path[-1] != (si, sj):
                path.append(came[path[-1]])
            path.reverse()
            return path, n_expanded
        for di, dj, step in moves:
            ni, nj = i + di, j + dj
            if not (0 <= ni < nx and 0 <= nj < ny) or occ[ni, nj]:
                continue
            if di != 0 and dj != 0 and (occ[i + di, j] or occ[i, j + dj]):
                continue
            ng = g + step
            if ng < g_cost.get((ni, nj), math.inf):
                g_cost[(ni, nj)] = ng
                came[(ni, nj)] = (i, j)
                heapq.heappush(open_heap, (ng + math.hypot(gi - ni, gj - nj), ng, ni, nj))
    return None, n_expanded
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
    xmin, ymin, xmax, ymax = bounds
    nodes = [np.asarray(start, float)]
    parent = [-1]
    cost = [0.0]
    first_iter = None
    goal_np = np.asarray(goal, float)

    def segment_cost(a, b):
        return float(np.linalg.norm(np.asarray(b, float) - np.asarray(a, float)))

    for it in range(n_iter):
        # sample: goal with probability goal_bias, else uniform in bounds
        if rng.random() < goal_bias:
            q = goal_np
        else:
            q = np.array([rng.uniform(xmin, xmax), rng.uniform(ymin, ymax)])
        # nearest node
        dists = [np.linalg.norm(q - p) for p in nodes]
        ni = int(np.argmin(dists))
        p_near = nodes[ni]
        d_near = dists[ni]
        if d_near <= step:
            q_new = q
        else:
            q_new = p_near + (q - p_near) * (step / d_near)
        if not is_free(p_near, q_new):
            continue
        # choose parent among nodes within radius
        r2 = radius * radius
        cands = [k for k in range(len(nodes)) if np.dot(nodes[k] - q_new, nodes[k] - q_new) <= r2
                 and is_free(nodes[k], q_new)]
        best_parent, best_cost = ni, cost[ni] + segment_cost(p_near, q_new)
        for k in cands:
            c = cost[k] + segment_cost(nodes[k], q_new)
            if c < best_cost:
                best_parent, best_cost = k, c
        nodes.append(q_new)
        parent.append(best_parent)
        cost.append(best_cost)
        # rewire neighbours through the new node
        n_idx = len(nodes) - 1
        for k in cands:
            c = cost[n_idx] + segment_cost(q_new, nodes[k])
            if c < cost[k]:
                parent[k] = n_idx
                cost[k] = c
        # goal reached?
        if first_iter is None and np.linalg.norm(q_new - goal_np) <= goal_tol and is_free(q_new, goal_np):
            first_iter = it
    # build path from the best goal-reaching node; the cost is the real length of that path
    if first_iter is None:
        return None, {"n_nodes": len(nodes), "cost": math.inf, "first_iter": None}
    best_k, best_c = None, math.inf
    for k in range(len(nodes)):
        if np.linalg.norm(nodes[k] - goal_np) <= goal_tol and is_free(nodes[k], goal_np):
            # walk the parent chain and sum the segment lengths (exact path length)
            chain, kk = [], k
            while kk != -1:
                chain.append(kk)
                kk = parent[kk]
            chain.reverse()
            pts_k = [nodes[c] for c in chain] + [goal_np]
            c = float(np.sum(np.linalg.norm(np.diff(pts_k, axis=0), axis=1)))
            if c < best_c:
                best_k, best_c = k, c
    pts = [goal_np]
    k = best_k
    while k != -1:
        pts.append(nodes[k])
        k = parent[k]
    pts.reverse()
    return np.array(pts), {"n_nodes": len(nodes), "cost": float(best_c), "first_iter": first_iter}
    # END TODO 4


# ============================================================================ TODO 5 · smoothing
def shortcut(path, is_free, rng, n_iter: int = 200):
    """Random shortcutting: pick two points on the path, and if the straight segment between them is free,
    replace everything in between by that segment. The first and last points never move.

    Returns:
        ``(N, 2)`` array, never longer than the input path.
    """
    # BEGIN TODO 5
    p = np.asarray(path, float).copy()
    if len(p) > 2:
        for _ in range(n_iter):
            if len(p) <= 2:
                break
            a_idx = int(rng.integers(0, len(p) - 1))
            b_idx = int(rng.integers(a_idx + 1, len(p)))
            if b_idx - a_idx <= 1:
                continue
            if is_free(p[a_idx], p[b_idx]):
                p = np.vstack([p[:a_idx + 1], p[b_idx:]])
    return p
    # END TODO 5


def path_curvature(path, spacing: float = 0.05) -> np.ndarray:
    """Curvature (1/m) along the path after ``world.resample(path, spacing)``.

    For three consecutive points ``a, b, c`` use the Menger curvature ``4 * area(a, b, c) / (|ab| |bc| |ca|)``
    with a sign: positive for a left turn. Returns an array with one value per interior point
    (empty if fewer than 3 points).
    """
    # BEGIN TODO 5
    p = resample(path, spacing)
    if len(p) < 3:
        return np.array([])
    a = p[:-2]
    b = p[1:-1]
    c = p[2:]
    ab = b - a
    ac = c - a
    bc = c - b
    # twice the signed area of triangle abc, positive when c is LEFT of a->b (left turn)
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    lab = np.linalg.norm(ab, axis=1)
    lbc = np.linalg.norm(bc, axis=1)
    lca = np.linalg.norm(a - c, axis=1)
    denom = lab * lbc * lca
    with np.errstate(divide="ignore", invalid="ignore"):
        k = 2.0 * cross / denom   # Menger: 4*area/(|ab||bc||ca|), area = |cross|/2
    k = np.where(np.isfinite(k), k, 0.0)
    return k
    # END TODO 5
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
    pose = np.asarray(pose, float)
    path = np.asarray(path, float)
    x, y, yaw = pose
    # 1. move idx forward to the closest point, searching at most 2*lookahead metres of path ahead
    i = int(idx)
    d_closest = np.linalg.norm(path[i] - pose[:2])
    while i + 1 < len(path):
        d_next = np.linalg.norm(path[i + 1] - pose[:2])
        if d_next < d_closest:
            d_closest = d_next
            i += 1
        else:
            break
    idx_new = i
    # 2. target: first point at least ``lookahead`` m away, searching forward from idx
    target = path[-1]
    L = np.linalg.norm(target - pose[:2])
    for k in range(idx_new, len(path)):
        d = np.linalg.norm(path[k] - pose[:2])
        if d >= lookahead:
            target = path[k]
            L = d
            break
    # 3. bearing in the robot frame
    dx, dy = target - pose[:2]
    alpha = wrap(math.atan2(dy, dx) - yaw)
    if abs(alpha) > math.pi / 2:
        v, w = 0.0, w_max * (1.0 if alpha > 0 else -1.0)
    else:
        w = 2.0 * v_ref * math.sin(alpha) / L
        v = v_ref
        if abs(w) > w_max:
            v = v_ref * w_max / abs(w)
            w = w_max * (1.0 if w > 0 else -1.0)
    return v, w, idx_new, target
    # END TODO 6


# ============================================================================ TODO 7 · closed loop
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
    pts = resample(path, 0.05)
    goal = pts[-1]
    state = np.array([world.start[0], world.start[1], world.start[2], 0.0, 0.0], float) if start_pose is None \
        else np.array([start_pose[0], start_pose[1], start_pose[2], 0.0, 0.0], float)
    traj = [state.copy()]
    idx = 0
    t = 0.0
    status = "timeout"
    while t < max_time - 1e-9:
        dist_goal = np.linalg.norm(state[:2] - goal)
        if dist_goal <= goal_tol:
            status = "goal"
            break
        v_ref_t = v_ref
        if dist_goal < lookahead:
            v_ref_t = max(0.1, v_ref * dist_goal / lookahead)
        v_cmd, w_cmd, idx, _ = pure_pursuit(state[:3], pts, idx, lookahead, v_ref=v_ref_t)
        state = unicycle_step(state, v_cmd, w_cmd, DT)
        traj.append(state.copy())
        t += DT
        if world.collides(state[:2]):
            status = "collision"
            break
    else:
        status = "timeout"
    return {"status": status, "time": t, "traj": np.array(traj)}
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
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
