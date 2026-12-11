"""Your code for the AV branch: fill in every ``# BEGIN TODO n`` ... ``# END TODO n`` block.

The names and signatures of ``astar``, ``quintic_lane_change``, ``pid_step``, ``pure_pursuit``, ``stanley``,
``mpc_step`` and ``Controller`` are the same as in ``avsim/stubs.py`` (see ``avsim/docs`` in the AV-SIM repo).
Units: metres, seconds, radians. Angles counter-clockwise, ``yaw = 0`` along +x.

TODO 1  bicycle_step, turning_radius          kinematics
TODO 2  astar, plan_parking                   grid planning (parking lot)
TODO 3  quintic_lane_change, min_duration     trajectory for a lane change
TODO 4  pid_step                              speed control
TODO 5  pure_pursuit, stanley                 steering laws
TODO 6  LaneKeeper                            closed loop in one lane
TODO 7  Controller                            full highway driver (lane changes + traffic)
Bonus   mpc_step, safety_filter
"""
from __future__ import annotations

import heapq
import math

import numpy as np

from .scaffold import DriverScaffold, curve_speed

__all__ = ["bicycle_step", "turning_radius", "astar", "inflate", "plan_parking", "quintic_lane_change",
           "min_duration", "resample", "fillet", "pid_step", "pure_pursuit", "stanley", "LaneKeeper", "Controller", "mpc_step",
           "safety_filter", "WHEELBASE", "MAX_STEER"]

WHEELBASE = 2.8   # m, same car as avsim.vehicle.CAR
MAX_STEER = 0.55  # rad


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ============================================================================ TODO 1 · kinematics
def bicycle_step(state, steer: float, accel: float, dt: float = 0.05, wheelbase: float = WHEELBASE):
    """One Euler step of the kinematic bicycle, reference point at the centre of the car (``lr = L / 2``).

    ``beta = atan(lr / L * tan(steer))``; ``x += v cos(yaw + beta) dt``; ``y += v sin(yaw + beta) dt``;
    ``yaw += v / lr * sin(beta) dt``; ``v = max(0, v + accel dt)``. (The engine ``avsim.vehicle.step_bicycle``
    uses the midpoint of ``v`` and ``yaw`` instead, so after 5 s the two differ by ~0.2 m: integration error.)

    Args:
        state: ``[x, y, yaw, v]``.
        steer: Front-wheel angle (rad), already within limits.
        accel: Acceleration (m/s^2).

    Returns:
        New ``np.array([x, y, yaw, v])``.
    """
    # BEGIN TODO 1
    x, y, yaw, v = state
    lr = wheelbase / 2.0
    beta = math.atan(lr / wheelbase * math.tan(steer))
    v_new = max(0.0, v + accel * dt)
    return np.array([
        x + v * math.cos(yaw + beta) * dt,
        y + v * math.sin(yaw + beta) * dt,
        yaw + v / lr * math.sin(beta) * dt,
        v_new,
    ])
    # END TODO 1


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    # BEGIN TODO 1
    if steer == 0.0:
        return math.inf
    return wheelbase / math.tan(steer)
    # END TODO 1


# ============================================================================ TODO 2 · grid planning
def inflate(grid, radius_cells: int):
    """Grow obstacles by ``radius_cells`` (disc kernel) so the car can be planned as a point. Given."""
    g = np.asarray(grid, bool)
    out = g.copy()
    r = int(radius_cells)
    H, W = g.shape
    for dr in range(-r, r + 1):
        for dc in range(-r, r + 1):
            if dr * dr + dc * dc > r * r + 0.5 or (dr == 0 and dc == 0):
                continue
            src = g[max(0, -dr):H - max(0, dr), max(0, -dc):W - max(0, dc)]
            out[max(0, dr):H - max(0, -dr), max(0, dc):W - max(0, -dc)] |= src
    return out


def astar(blocked, start, goal):
    """A* between two ``(row, col)`` cells of a boolean grid (``True`` = blocked).

    8-connected moves (cost 1 straight, sqrt(2) diagonal), Euclidean heuristic, and no corner cutting:
    a diagonal move is forbidden when either of the two cells it passes between is blocked.

    Returns:
        List of ``(row, col)`` from start to goal (both included), or ``None`` if unreachable.
    """
    # BEGIN TODO 2
    H, W = blocked.shape
    sr, sc = int(start[0]), int(start[1])
    gr, gc = int(goal[0]), int(goal[1])
    if blocked[sr, sc] or blocked[gr, gc]:
        return None
    g_cost = {(sr, sc): 0.0}
    came = {}
    open_heap = [(math.hypot(gr - sr, gc - sc), 0.0, sr, sc)]
    closed = set()
    moves = ((1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
             (1, 1, math.sqrt(2.0)), (1, -1, math.sqrt(2.0)),
             (-1, 1, math.sqrt(2.0)), (-1, -1, math.sqrt(2.0)))
    while open_heap:
        _, g, r, c = heapq.heappop(open_heap)
        if (r, c) in closed:
            continue
        closed.add((r, c))
        if (r, c) == (gr, gc):
            path = [(r, c)]
            while path[-1] != (sr, sc):
                path.append(came[path[-1]])
            path.reverse()
            return path
        for dr, dc, step in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W) or blocked[nr, nc]:
                continue
            if dr != 0 and dc != 0 and (blocked[r + dr, c] or blocked[r, c + dc]):
                continue
            ng = g + step
            if ng < g_cost.get((nr, nc), math.inf):
                g_cost[(nr, nc)] = ng
                came[(nr, nc)] = (r, c)
                heapq.heappush(open_heap, (ng + math.hypot(gr - nr, gc - nc), ng, nr, nc))
    return None
    # END TODO 2


def plan_parking(env, margin_cells: int = 1, margin: float = 0.3, radius: float = 3.0, spacing: float = 0.25):
    """Path from ``env.start`` to ``env.goal`` in a ``parking_aa`` scenario.

    Steps: inflate the grid by ``margin_cells + 1`` (fall back to thinner margins if no path), free the
    start and goal cells, run ``astar``, convert cells to their centres in metres, pin the first and last
    point to the exact start and goal, then remove waypoints while the straight shortcut stays clear
    (every 0.25 m the car footprint ``env.pose_free(x, y, heading)`` is free, also shifted ``margin`` m to
    either side),
    round every corner with the given ``fillet`` (arc of ``radius`` m, so curvature <= 1/radius where the
    arc fits; ``env.check_path`` wants <= 0.40 1/m) and resample every ``spacing`` metres: the built-in follower looks for the NEAREST waypoint, so a
    sparse path cannot be followed.

    Returns:
        ``(n, 2)`` array of ``[x, y]`` (m), or ``None``.
    """
    # BEGIN TODO 2
    grid = np.asarray(env.grid, bool)
    sx, sy, syaw = env.start
    gx, gy, gyaw = env.goal
    start = env.cell_of(sx, sy)
    goal = env.cell_of(gx, gy)
    cell = env.cell
    for mc in (margin_cells + 1, margin_cells, 0):
        blk = inflate(grid, mc) if mc > 0 else grid.copy()
        # free the start and goal cells (plus their immediate neighbours)
        for (r, c) in (start, goal):
            rr0, rr1 = max(0, r - 1), min(blk.shape[0], r + 2)
            cc0, cc1 = max(0, c - 1), min(blk.shape[1], c + 2)
            blk[rr0:rr1, cc0:cc1] = False
        cells = astar(blk, start, goal)
        if cells is not None:
            break
    if cells is None:
        return None
    pts = np.array([[c * cell + 0.5 * cell, r * cell + 0.5 * cell] for r, c in cells], float)
    pts[0] = np.array([sx, sy])
    pts[-1] = np.array([gx, gy])

    def clear(p, q):
        heading = math.atan2(q[1] - p[1], q[0] - p[0])
        length = math.hypot(*(q - p))
        n = max(2, int(math.ceil(length / 0.25)))
        for i in range(n + 1):
            x, y = p + (q - p) * i / n
            if not env.pose_free(x, y, heading):
                return False
            for side in (-margin, margin):
                nx = x - math.sin(heading) * side
                ny = y + math.cos(heading) * side
                if not env.pose_free(nx, ny, heading):
                    return False
        return True

    keep = [0]
    i = 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not clear(pts[i], pts[j]):
            j -= 1
        keep.append(j)
        i = j
    pts = pts[keep]
    pts = fillet(pts, radius, env.pose_free, 0.25)
    return resample(pts, spacing)
    # END TODO 2


def fillet(path, radius: float, free, step: float = 0.25):
    """Replace each corner of a polyline by a circular arc tangent to both legs. Given.

    The arc radius is ``radius``, smaller if a leg is too short (an arc may use at most half of a middle
    leg and all but 0.5 m of a first or last leg) or if ``free(x, y, heading)`` fails on the arc; a corner
    whose radius drops under 1 m is kept sharp.
    """
    p = np.asarray(path, float)
    if len(p) < 3:
        return p
    out = [p[0]]
    for i in range(1, len(p) - 1):
        a, c, b = p[i - 1], p[i], p[i + 1]
        l1, l2 = np.hypot(*(c - a)), np.hypot(*(b - c))
        u1, u2 = (c - a) / l1, (b - c) / l2
        cross = u1[0] * u2[1] - u1[1] * u2[0]
        theta = math.atan2(abs(cross), float(u1 @ u2))  # turning angle
        if theta < 1e-3:
            out.append(c)
            continue
        cap1 = l1 - 0.5 if i == 1 else 0.5 * l1
        cap2 = l2 - 0.5 if i == len(p) - 2 else 0.5 * l2
        r = min(radius, max(min(cap1, cap2), 0.0) / math.tan(theta / 2))
        arc = None
        while r >= 1.0:
            t = r * math.tan(theta / 2)
            start = c - u1 * t
            normal = np.array([-u1[1], u1[0]]) * math.copysign(1.0, cross)
            centre = start + normal * r
            n = max(2, int(math.ceil(r * theta / step)))
            phi0 = math.atan2(*(start - centre)[::-1])
            phis = phi0 + math.copysign(1.0, cross) * theta * np.arange(n + 1) / n
            cand = centre + r * np.stack([np.cos(phis), np.sin(phis)], axis=1)
            heads = phis + math.copysign(math.pi / 2, cross)
            if all(free(q[0], q[1], h) for q, h in zip(cand, heads)):
                arc = cand
                break
            r *= 0.7
        out.extend(arc if arc is not None else [c])
    out.append(p[-1])
    return np.array(out)




def resample(path, spacing: float = 0.25):
    """Points every ``spacing`` metres along a polyline (first and last point kept). Given."""
    p = np.asarray(path, float)
    cum = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(p, axis=0).T))])
    if cum[-1] < 1e-9:
        return p[:1].copy()
    s = np.append(np.arange(0.0, cum[-1], spacing), cum[-1])
    return np.stack([np.interp(s, cum, p[:, 0]), np.interp(s, cum, p[:, 1])], axis=1)


# ============================================================================ TODO 3 · lane change
def quintic_lane_change(road, s0: float, d0: float, d_dot0: float, d1: float, v: float, T: float, dt: float = 0.1):
    """Lateral quintic ``d(t) = sum c_i t^i`` from ``d0`` to ``d1`` in ``T`` seconds at constant speed ``v``.

    Boundary conditions: ``d(0) = d0``, ``d'(0) = d_dot0``, ``d''(0) = 0``, ``d(T) = d1``, ``d'(T) = d''(T) = 0``.
    Sample ``t = 0, dt, ..., T``; ``s = s0 + v t``; ``xy`` from ``road.to_xy(s, d)``.

    Returns:
        dict ``t, s, d, xy (n, 2), jerk_cost`` (``sum(d'''(t)^2) * dt``) and ``coeffs`` (6,), lowest order first.
    """
    # BEGIN TODO 3
    ts = np.arange(0.0, T + dt / 2, dt)
    D = d1 - d0
    c = np.zeros(6)
    c[0] = d0
    c[1] = d_dot0
    # solve c3, c4, c5 from d(T)=d1, d'(T)=0, d''(T)=0 (d''(0)=0 already)
    A = np.array([[T ** 3, T ** 4, T ** 5],
                  [3 * T ** 2, 4 * T ** 3, 5 * T ** 4],
                  [6 * T, 12 * T ** 2, 20 * T ** 3]], float)
    b = np.array([D - d_dot0 * T, -d_dot0, 0.0], float)
    c3, c4, c5 = np.linalg.solve(A, b)
    c[3], c[4], c[5] = c3, c4, c5
    d = c[0] + c[1] * ts + c[3] * ts ** 3 + c[4] * ts ** 4 + c[5] * ts ** 5
    s = s0 + v * ts
    x, y, _ = road.to_xy(s, d)
    xy = np.stack([x, y], axis=1)
    jerk = 6 * c3 + 24 * c4 * ts + 60 * c5 * ts ** 2
    return {"t": ts, "s": s, "d": d, "xy": xy, "jerk_cost": float(np.sum(jerk ** 2) * dt), "coeffs": c}
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    T_a = math.sqrt(10.0 / math.sqrt(3.0) * abs(D) / a_lat_max)
    T_j = (60.0 * abs(D) / j_lat_max) ** (1.0 / 3.0)
    return max(T_a, T_j)
    # END TODO 3


# ============================================================================ TODO 4 · PID
def pid_step(state, err: float, dt: float, kp: float, ki: float = 0.0, kd: float = 0.0,
             limit: float = float("inf"), i_limit: float = float("inf")):
    """One PID step without hidden state; ``state = (integral, previous_error)``, start with ``(0.0, None)``.

    ``integral`` is clamped to ``[-i_limit, i_limit]`` (anti wind-up); the derivative is 0 on the first call;
    ``u = kp e + ki integral + kd de/dt`` is clipped to ``[-limit, limit]``.

    Returns:
        ``(u, (integral, err))``.
    """
    # BEGIN TODO 4
    integral, prev = state
    integral = integral + err * dt
    integral = max(-i_limit, min(i_limit, integral))
    de = 0.0 if prev is None else (err - prev) / dt
    u = kp * err + ki * integral + kd * de
    u = max(-limit, min(limit, u))
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    dx = target[0] - pose[0]
    dy = target[1] - pose[1]
    lx = math.cos(pose[2]) * dx + math.sin(pose[2]) * dy
    ly = -math.sin(pose[2]) * dx + math.cos(pose[2]) * dy
    l2 = lx * lx + ly * ly
    if l2 < 1e-6:
        return 0.0
    return math.atan2(2.0 * wheelbase * ly, l2)
    # END TODO 5


def stanley(pose, v: float, path_xy, path_yaw, k: float = 1.2, k_soft: float = 1.0, wheelbase: float = WHEELBASE) -> float:
    """Stanley steering (rad) measured at the front axle (``pose`` is the car centre, front = centre + L/2).

    Nearest path point ``p`` to the front axle; cross-track error ``e`` positive when the axle is LEFT of the path;
    return ``wrap(path_yaw[p] - yaw) + atan2(-k e, v + k_soft)``.
    """
    # BEGIN TODO 5
    fx = pose[0] + wheelbase / 2.0 * math.cos(pose[2])
    fy = pose[1] + wheelbase / 2.0 * math.sin(pose[2])
    d2 = (path_xy[:, 0] - fx) ** 2 + (path_xy[:, 1] - fy) ** 2
    p = int(np.argmin(d2))
    tx, ty = path_xy[p]
    yaw_p = path_yaw[p]
    # cross-track error, positive when the front axle is LEFT of the path
    e = -(fx - tx) * math.sin(yaw_p) + (fy - ty) * math.cos(yaw_p)
    return _wrap(_wrap(yaw_p - pose[2]) + math.atan2(-k * e, v + k_soft))
    # END TODO 5


# ============================================================================ TODO 6 · lane keeper
class LaneKeeper:
    """Keeps the lane the car starts in at ``v_set`` (curve speed limit applied), no lane changes.

    Args:
        road: ``avsim.road.Road``.
        v_set: Cruise speed (m/s).
        law: ``'stanley'`` or ``'pure_pursuit'``.
        k: Stanley gain.
        ld_gain: Pure-pursuit look-ahead ``max(ld_min, ld_gain * v)`` (m).
        ld_min: Minimum look-ahead (m).
        ff: Add curvature feed-forward ``atan(L * kappa)`` to Stanley.
        kp_v, ki_v: PI gains of the speed loop (``pid_step``).

    ``LaneKeeper(...)(obs) -> (steer, accel)``.
    """

    def __init__(self, road, v_set: float = 23.0, law: str = "stanley", k: float = 1.2, ld_gain: float = 0.5,
                 ld_min: float = 4.0, ff: bool = True, kp_v: float = 0.6, ki_v: float = 0.05):
        if law not in ("stanley", "pure_pursuit"):
            raise ValueError("law must be 'stanley' or 'pure_pursuit'")
        self.road, self.v_set, self.law, self.k = road, v_set, law, k
        self.ld_gain, self.ld_min, self.ff, self.kp_v, self.ki_v = ld_gain, ld_min, ff, kp_v, ki_v
        self.lane_d = None
        self.pid = (0.0, None)

    def __call__(self, obs):
        # BEGIN TODO 6
        s, d, _ = (float(q) for q in obs["frenet"])
        pose = np.asarray(obs["ego"][:3], float)
        v = float(obs["ego"][3])
        if self.lane_d is None:
            self.lane_d = float(self.road.lane_d(int(self.road.lane_index(d))))
        if self.law == "pure_pursuit":
            s_ahead = s + max(self.ld_min, self.ld_gain * v)
            tx, ty, _ = self.road.to_xy(s_ahead, self.lane_d)
            steer = pure_pursuit(pose, np.array([tx, ty]))
        else:
            offs = np.arange(-10.0, 60.0, 1.0)
            ss = s + offs
            X, Y, YAW = self.road.at(ss)
            X = X - np.sin(YAW) * self.lane_d
            Y = Y + np.cos(YAW) * self.lane_d
            steer = stanley(pose, v, np.stack([X, Y], axis=1), YAW, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * float(self.road.curvature_at(s)))
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        v_cmd = curve_speed(self.road, s, self.v_set)
        accel, self.pid = pid_step(self.pid, v_cmd - v, 0.05, self.kp_v, self.ki_v)
        return steer, accel
        # END TODO 6


# ============================================================================ TODO 7 · full driver
class Controller(DriverScaffold):
    """Driver for ``drive_course``: ``Controller(road)(obs) -> (steer_rad, accel_mps2, extras)``.

    Given by the scaffold: ``perceive``, ``lead_gap``, ``lane_is_safe``, ``blocked_ahead``, ``speed_command``.
    You write the behaviour: when to change lane (a slower car blocks us and the target lane is safe; go back
    right when the right lane is free), the lateral plan (``quintic_lane_change`` with ``T = max(t_lc,
    min_duration(...))``) and the tracking (Stanley on the planned ``d`` + curvature feed-forward).
    """

    def __init__(self, road, v_set: float = 23.0, t_lc: float = 4.5, k_lat: float = 1.5, k_soft: float = 2.0,
                 **scaffold_kw):
        super().__init__(road, v_set, t_lc, **scaffold_kw)   # e.g. j_brake, j_up
        self.k_lat, self.k_soft = k_lat, k_soft
        self.plan = None       # dict from quintic_lane_change while a lane change is running
        self.target = None     # lane index we are driving in / towards
        self.accel = 0.0
        self.cooldown = 0.0    # seconds before another lane change may start

    def _d_ref(self, t, lane_d):
        """Lateral reference (m) at time ``t``: the running quintic, else the target lane centre (no side effects)."""
        # BEGIN TODO 7
        if self.plan is not None:
            t_run = t - self.t0
            if t_run > self.plan["t"][-1]:
                self.plan = None
            else:
                return float(np.interp(t_run, self.plan["t"], self.plan["d"]))
        return lane_d
        # END TODO 7

    def _d_ref_s(self, s_ref, lane_d):
        """Lateral reference (m) at arclength ``s_ref``: the quintic read as a SPATIAL path
        (``d(s) = d(t)`` with ``t = (s - s_plan0) / v_plan``), so the path ahead of the car is
        continuous when the plan starts; falls back to the target lane centre."""
        # BEGIN TODO 7
        if self.plan is None:
            return lane_d
        s_end = self.plan_s0 + self.plan_v * self.plan["t"][-1]
        if s_ref >= s_end:
            return float(self.plan["d"][-1])
        t_run = max(0.0, (s_ref - self.plan_s0) / max(self.plan_v, 1.0))
        return float(np.interp(t_run, self.plan["t"], self.plan["d"]))
        # END TODO 7

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        if self.plan is not None or self.cooldown > 0.0:
            return
        lane_now = int(self.road.lane_index(d))
        lane_t = lane_now if self.target is None else self.target
        d_t = float(self.road.lane_d(lane_t))
        want = None
        if self.blocked_ahead(d_t, s, v, acts):
            for cand in (lane_t + 1, lane_t - 1):
                if 0 <= cand < self.road.lanes and self.lane_is_safe(cand, s, d, v, acts):
                    want = cand
                    break
        elif lane_t == lane_now and lane_t > 0 and self.lane_is_safe(lane_t - 1, s, d, v, acts):
            want = lane_t - 1   # keep right when the right lane is free
        if want is not None and want != lane_t:
            d_goal = float(self.road.lane_d(want))
            T = max(self.t_lc, min_duration(d_goal - d))
            self.plan = quintic_lane_change(self.road, s, d, 0.0, d_goal, v, T)
            self.plan_s0, self.plan_v = s, max(v, 1.0)
            self.t0 = obs["t"]
            self.target = want
            self.cooldown = T + 1.0
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        acts = self.perceive(obs)
        s, d, _ = (float(q) for q in obs["frenet"])
        pose = np.asarray(obs["ego"][:3], float)
        v = float(obs["ego"][3])
        self._decide(obs, s, d, v, acts)
        self.cooldown = max(0.0, self.cooldown - 0.05)
        lane_t = self.target if self.target is not None else int(self.road.lane_index(d))
        lane_d_t = float(self.road.lane_d(lane_t))
        offs = np.arange(-10.0, 60.0, 1.0)
        ss = s + offs
        X, Y, YAW = self.road.at(ss)
        d_here = np.array([self._d_ref_s(si, lane_d_t) for si in ss])
        X = X - np.sin(YAW) * d_here
        Y = Y + np.cos(YAW) * d_here
        steer = stanley(pose, v, np.stack([X, Y], axis=1), YAW, k=self.k_lat, k_soft=self.k_soft)
        steer += math.atan(WHEELBASE * float(self.road.curvature_at(s)))
        steer = max(-MAX_STEER, min(MAX_STEER, steer))
        self.accel = self.speed_command(s, d, v, [lane_d_t], acts, self.accel)
        return steer, self.accel
        # END TODO 7


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt`` (same signature as ``avsim.stubs``).

    The predicted errors are linear in ``u``, so the cost is a quadratic ``0.5 u^T H u + g^T u + c``. Solve it by
    projected gradient (step ``1 / lambda_max(H)``), projecting after every step onto ``|u| <= max_steer`` and the
    rate limit (clip each ``u[k]`` to ``u[k-1] +- max_rate dt`` in order).

    Returns:
        ``(steer, info)`` with ``info = {"u": (N,), "e_y": (N+1,), "e_psi": (N+1,), "cost": float}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe.

    1. Lateral: the bicycle at speed ``v`` and steering ``delta`` has ``a_lat = v^2 tan(delta) / L``; clamp
       ``|delta| <= atan(a_lat_max L / v^2)``.
    2. Longitudinal: with a car ahead (``gap`` m, closing speed ``v - v_lead > 0``) and time to collision
       ``gap / (v - v_lead) < ttc_min``, command at most the deceleration that stops the closing before
       ``d0``: ``-(v - v_lead)^2 / (2 max(gap - d0, 0.5))`` (and never weaker than the planner's command).

    Returns:
        ``(steer, accel, info)`` with ``info = {"lat_clamped": bool, "ttc": float, "brake": bool}``.
    """
    # BEGIN BONUS
    raise NotImplementedError("bonus chưa làm")
    # END BONUS
