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
    x, y, yaw, v = state
    L = wheelbase
    lr = L / 2.0
    beta = math.atan((lr / L) * math.tan(steer))
    x_new = x + v * math.cos(yaw + beta) * dt
    y_new = y + v * math.sin(yaw + beta) * dt
    yaw_new = yaw + (v / lr) * math.sin(beta) * dt
    v_new = max(0.0, v + accel * dt)
    return np.array([x_new, y_new, yaw_new, v_new])


def turning_radius(steer: float, wheelbase: float = WHEELBASE) -> float:
    """Radius (m) of the circle driven by the rear axle at a constant steering angle: ``L / tan(steer)``.

    Returns ``inf`` for ``steer == 0``; the sign follows the steering (positive = left).
    """
    if abs(steer) < 1e-12:
        return float("inf")
    return wheelbase / math.tan(steer)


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
    blocked = np.asarray(blocked, bool)
    H, W = blocked.shape
    start = tuple(start)
    goal = tuple(goal)

    if blocked[start] or blocked[goal]:
        return None
    # 8-connected: (dr, dc, cost)
    moves = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)),
        (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2)),
    ]

    def h(r, c):
        return math.hypot(r - goal[0], c - goal[1])

    open_set = []  # (f, g, r, c)
    heapq.heappush(open_set, (h(*start), 0.0, start[0], start[1]))
    came_from = {}
    g_score = {start: 0.0}
    closed = set()

    while open_set:
        f, g, r, c = heapq.heappop(open_set)
        node = (r, c)
        if node in closed:
            continue
        if node == goal:
            # reconstruct path
            path = [node]
            while node in came_from:
                node = came_from[node]
                path.append(node)
            path.reverse()
            return path
        closed.add(node)

        for dr, dc, cost in moves:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < H and 0 <= nc < W):
                continue
            if blocked[nr, nc]:
                continue
            # no corner cutting
            if dr != 0 and dc != 0:
                if blocked[r + dr, c] or blocked[r, c + dc]:
                    continue
            ng = g + cost
            neighbor = (nr, nc)
            if neighbor in closed:
                continue
            if ng < g_score.get(neighbor, float("inf")):
                g_score[neighbor] = ng
                came_from[neighbor] = node
                heapq.heappush(open_set, (ng + h(nr, nc), ng, nr, nc))
    return None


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
    grid = env.grid          # True = blocked
    start_xy = np.asarray(env.start, float)[:2]
    goal_xy = np.asarray(env.goal, float)[:2]
    cell = env.cell     # metres per cell

    def cell_of(xy):
        # centre of cell (r, c) is at (c+0.5)*cell, (r+0.5)*cell  (tuỳ env, nhưng thường vậy)
        c = int(xy[0] / cell)
        r = int(xy[1] / cell)
        return r, c

    # try decreasing inflation
    for m in range(margin_cells + 1, -1, -1):
        blocked = inflate(grid, m)
        sr, sc = cell_of(start_xy)
        gr, gc = cell_of(goal_xy)
        # free start & goal
        if 0 <= sr < blocked.shape[0] and 0 <= sc < blocked.shape[1]:
            blocked[sr, sc] = False
        if 0 <= gr < blocked.shape[0] and 0 <= gc < blocked.shape[1]:
            blocked[gr, gc] = False

        path_cells = astar(blocked, (sr, sc), (gr, gc))
        if path_cells is None:
            continue

        # cells → centres in metres
        pts = []
        for r, c in path_cells:
            x = (c + 0.5) * cell
            y = (r + 0.5) * cell
            pts.append([x, y])
        pts = np.asarray(pts, float)
        pts[0] = start_xy
        pts[-1] = goal_xy

        # shortcut: remove intermediate points while straight line stays free
        def line_free(a, b):
            dist = np.hypot(*(b - a))
            if dist < 1e-6:
                return True
            n = max(2, int(math.ceil(dist / 0.25)))
            for i in range(n + 1):
                t = i / n
                p = a + t * (b - a)
                # heading along the segment
                heading = math.atan2(b[1] - a[1], b[0] - a[0])
                if not env.pose_free(p[0], p[1], heading):
                    return False
                # also check shifted left/right by margin
                nx, ny = -math.sin(heading), math.cos(heading)
                if not env.pose_free(p[0] + margin * nx, p[1] + margin * ny, heading):
                    return False
                if not env.pose_free(p[0] - margin * nx, p[1] - margin * ny, heading):
                    return False
            return True

        simplified = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1:
                if line_free(pts[i], pts[j]):
                    break
                j -= 1
            simplified.append(pts[j])
            i = j
        path = np.asarray(simplified, float)

        # fillet corners
        def free(x, y, heading):
            return env.pose_free(x, y, heading)

        path = fillet(path, radius, free, step=0.25)
        path = resample(path, spacing)
        return path

    return None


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
    # d(t) = c0 + c1 t + c2 t² + c3 t³ + c4 t⁴ + c5 t⁵
    # BC: d(0)=d0, d'(0)=d_dot0, d''(0)=0
    #     d(T)=d1, d'(T)=0, d''(T)=0
    c0 = d0
    c1 = d_dot0
    c2 = 0.0
    # solve for c3,c4,c5
    # d(T)  = c0 + c1 T + c2 T² + c3 T³ + c4 T⁴ + c5 T⁵ = d1
    # d'(T) = c1 + 2c2 T + 3c3 T² + 4c4 T³ + 5c5 T⁴ = 0
    # d''(T)= 2c2 + 6c3 T + 12c4 T² + 20c5 T³ = 0
    T2, T3, T4, T5 = T*T, T**3, T**4, T**5
    A = np.array([
        [T3,   T4,    T5],
        [3*T2, 4*T3,  5*T4],
        [6*T,  12*T2, 20*T3],
    ], dtype=float)
    b = np.array([
        d1 - c0 - c1*T - c2*T2,
        -c1 - 2*c2*T,
        -2*c2,
    ], dtype=float)
    c3, c4, c5 = np.linalg.solve(A, b)
    coeffs = np.array([c0, c1, c2, c3, c4, c5])

    t = np.arange(0.0, T + 0.5*dt, dt)
    if t[-1] < T - 1e-9:
        t = np.append(t, T)
    d = c0 + c1*t + c2*t**2 + c3*t**3 + c4*t**4 + c5*t**5
    s = s0 + v * t
    x, y, _ = road.to_xy(s, d)
    xy = np.stack([x, y], axis=1)

    # jerk = d''' = 6c3 + 24c4 t + 60c5 t²
    jerk = 6*c3 + 24*c4*t + 60*c5*t**2
    jerk_cost = float(np.sum(jerk**2) * dt)

    return {
        "t": t, "s": s, "d": d, "xy": xy,
        "jerk_cost": jerk_cost, "coeffs": coeffs
    }
    # END TODO 3


def min_duration(D: float, a_lat_max: float = 2.0, j_lat_max: float = 4.0) -> float:
    """Shortest ``T`` (s) for a rest-to-rest quintic of lateral size ``|D|`` (m) that respects both limits.

    For that quintic the peak lateral acceleration is ``10 / sqrt(3) * D / T^2`` and the peak jerk is
    ``60 * D / T^3`` (derive them: maxima of ``d''`` and ``d'''``).
    """
    # BEGIN TODO 3
    D = abs(D)
    if D < 1e-9:
        return 0.0
    # peak |a| = 10/√3 * D / T²  ≤ a_lat_max  →  T ≥ sqrt(10/√3 * D / a)
    # peak |j| = 60 * D / T³     ≤ j_lat_max  →  T ≥ cbrt(60 D / j)
    T_a = math.sqrt((10.0 / math.sqrt(3.0)) * D / a_lat_max)
    T_j = (60.0 * D / j_lat_max) ** (1.0 / 3.0)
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
    integral, prev_err = state
    integral = integral + err * dt
    integral = max(-i_limit, min(i_limit, integral))
    if prev_err is None:
        deriv = 0.0
    else:
        deriv = (err - prev_err) / dt if dt > 0 else 0.0
    u = kp * err + ki * integral + kd * deriv
    u = max(-limit, min(limit, u))
    return u, (integral, err)
    # END TODO 4


# ============================================================================ TODO 5 · steering laws
def pure_pursuit(pose, target, wheelbase: float = WHEELBASE) -> float:
    """Steering (rad) that puts a bicycle at ``pose = (x, y, yaw)`` on a circle through ``target = (x, y)``.

    With ``(lx, ly)`` the target in the car frame and ``l^2 = lx^2 + ly^2``: ``atan2(2 L ly, l^2)`` (0 if ``l^2 < 1e-6``).
    """
    # BEGIN TODO 5
    x, y, yaw = pose
    dx = target[0] - x
    dy = target[1] - y
    # transform to vehicle frame
    cos_y, sin_y = math.cos(yaw), math.sin(yaw)
    lx =  cos_y * dx + sin_y * dy
    ly = -sin_y * dx + cos_y * dy
    l2 = lx*lx + ly*ly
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
    x, y, yaw = pose
    # front axle
    fx = x + (wheelbase / 2.0) * math.cos(yaw)
    fy = y + (wheelbase / 2.0) * math.sin(yaw)

    path_xy = np.asarray(path_xy)
    dists = np.hypot(path_xy[:, 0] - fx, path_xy[:, 1] - fy)
    p = int(np.argmin(dists))

    # cross-track error: positive when front axle is LEFT of the path
    # path direction at p
    pyaw = path_yaw[p]
    dx = fx - path_xy[p, 0]
    dy = fy - path_xy[p, 1]
    # signed distance: left is positive
    e = dx * (-math.sin(pyaw)) + dy * math.cos(pyaw)

    heading_err = _wrap(pyaw - yaw)
    return heading_err + math.atan2(-k * e, v + k_soft)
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
        x, y, yaw, v = np.asarray(obs["ego"], float)[:4]
        s, d, _ = self.road.project(x, y)
        if self.lane_d is None:
            lane = int(np.clip(np.rint(d / self.road.lane_width + (self.road.lanes - 1) / 2),
                               0, self.road.lanes - 1))
            self.lane_d = float(self.road.lane_d(lane))

        kappa = float(self.road.curvature_at(s))
        v_cmd = min(self.v_set, curve_speed(self.road, s, self.v_set))
        accel, self.pid = pid_step(self.pid, v_cmd - v, float(obs.get("dt", 0.05)),
                                   self.kp_v, self.ki_v)

        if self.law == "stanley":
            path_s = s + np.arange(0.0, 60.0, 1.0)
            path_d = np.full_like(path_s, self.lane_d)
            px, py, path_yaw = self.road.to_xy(path_s, path_d)
            path_xy = np.stack([px, py], axis=1)
            steer = stanley((x, y, yaw), v, path_xy, path_yaw, k=self.k)
            if self.ff:
                steer += math.atan(WHEELBASE * kappa)
        else:
            ld = max(self.ld_min, self.ld_gain * v)
            target = self.road.to_xy(s + ld, self.lane_d)
            steer = pure_pursuit((x, y, yaw), target[:2])
        return float(np.clip(steer, -MAX_STEER, MAX_STEER)), float(accel)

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
            t0 = self.plan["t0"]          # thời điểm bắt đầu plan (bạn sẽ set ở _decide)
            tt = t - t0
            if 0.0 <= tt <= self.plan["t"][-1]:
                return float(np.interp(tt, self.plan["t"], self.plan["d"]))
        return float(lane_d)

    def _decide(self, obs, s, d, v, acts):
        """Pick the target lane; start a quintic plan when it changes."""
        # BEGIN TODO 7
        dt = obs.get("dt", 0.05)
        self.cooldown = max(0.0, self.cooldown - dt)

        # lane hiện tại / target
        if self.target is None:
            self.target = int(self.road.lane_index(d))

        cur_lane = self.target
        cur_d = float(self.road.lane_d(cur_lane))

        # đang trong quá trình đổi làn → giữ nguyên
        if self.plan is not None:
            t0 = self.plan["t0"]
            if obs["t"] - t0 < self.plan["t"][-1]:
                return
            # plan xong → cập nhật target
            self.plan = None
            self.cooldown = 1.5          # cooldown sau khi đổi xong

        if self.cooldown > 0:
            return

        # quyết định đổi làn
        want = cur_lane
        # ưu tiên về làn phải nếu trống
        if cur_lane > 0 and self.lane_is_safe(cur_lane - 1, s, d, v, acts):
            want = cur_lane - 1
        # nếu bị chặn phía trước thì tìm làn khác
        if self.blocked_ahead(cur_d, s, v, acts):
            for cand in (cur_lane + 1, cur_lane - 1):
                if 0 <= cand < self.road.lanes and self.lane_is_safe(cand, s, d, v, acts):
                    want = cand
                    break

        if want != cur_lane:
            d1 = float(self.road.lane_d(want))
            D = d1 - d
            T = max(self.t_lc, min_duration(D))
            plan = quintic_lane_change(self.road, s, d, 0.0, d1, max(v, 1.0), T)
            plan["t0"] = obs["t"]
            self.plan = plan
            self.target = want
        # END TODO 7

    def __call__(self, obs):
        # BEGIN TODO 7
        ego = np.asarray(obs["ego"], float)
        x, y, yaw, v = ego[0], ego[1], ego[2], ego[3]
        s, d, _ = self.road.project(x, y)
        # hoặc dùng sẵn: s, d = float(obs["frenet"][0]), float(obs["frenet"][1])
        acts = self.perceive(obs)

        self._decide(obs, s, d, v, acts)

        lane_d = float(self.road.lane_d(
            self.target if self.target is not None else int(self.road.lane_index(d))
        ))
        d_ref = self._d_ref(obs["t"], lane_d)

        ds = np.arange(0.0, 40.0, 1.0)
        path_s = s + ds
        path_d = np.full_like(path_s, d_ref)
        xs, ys, yaws = self.road.to_xy(path_s, path_d)
        path_xy = np.stack([xs, ys], axis=1)

        steer = stanley((x, y, yaw), v, path_xy, yaws, k=self.k_lat, k_soft=self.k_soft)
        kappa = float(self.road.curvature_at(s))
        steer += math.atan(WHEELBASE * kappa)
        steer = float(np.clip(steer, -MAX_STEER, MAX_STEER))

        # ACC should follow traffic in the lane we are driving toward; considering
        # every lane makes a distant stopped vehicle in an unrelated lane brake us.
        lanes_d = [lane_d]
        self.accel = self.speed_command(s, d, v, lanes_d, acts, self.accel,
                                        dt=float(obs.get("dt", 0.05)))

        return steer, float(self.accel)


# ============================================================================ Bonus · MPC and safety filter
def mpc_step(e_y: float, e_psi: float, v, kappa, steer_prev: float = 0.0, ref=0.0, horizon: int = 15, dt: float = 0.1,
             q_y: float = 2.0, q_psi: float = 0.5, r: float = 0.5, r_rate: float = 2.0, wheelbase: float = WHEELBASE,
             max_steer: float = MAX_STEER, max_rate: float = 1.2, iters: int = 60, warm=None):
    """Lateral MPC on ``e_y += v dt e_psi``, ``e_psi += (v dt / L) u - v kappa dt``.

    Cost is quadratic in u; solved by projected gradient with |u| ≤ max_steer and rate limits.
    """
    # BEGIN BONUS
    N = int(horizon)
    L = float(wheelbase)
    v = float(max(v, 1e-3))
    kappa = np.asarray(kappa, float).reshape(-1)
    if kappa.size < N:
        kappa = np.pad(kappa, (0, N - kappa.size), mode="edge")
    else:
        kappa = kappa[:N]

    # Linear prediction:
    # e_y[k+1]  = e_y[k]  + (v dt) e_psi[k]
    # e_psi[k+1]= e_psi[k] + (v dt / L) u[k] - v kappa[k] dt
    # → e = A0 + G u   (affine in u)
    Adt = v * dt
    Bpsi = Adt / L          # input matrix for e_psi
    kap_term = v * kappa * dt   # known disturbance on e_psi

    # Build free response (u=0) and input influence matrices
    ey = np.zeros(N + 1)
    ep = np.zeros(N + 1)
    ey[0], ep[0] = float(e_y), float(e_psi)
    for k in range(N):
        ey[k + 1] = ey[k] + Adt * ep[k]
        ep[k + 1] = ep[k] - kap_term[k]          # free (no u yet)

    # Influence of u on (ey, ep): G_y, G_psi shape (N+1, N)
    Gy = np.zeros((N + 1, N))
    Gp = np.zeros((N + 1, N))
    for j in range(N):
        # u[j] first affects ep[j+1]
        Gp[j + 1, j] = Bpsi
        Gy[j + 1, j] = 0.0
        for k in range(j + 1, N):
            Gy[k + 1, j] = Gy[k, j] + Adt * Gp[k, j]
            Gp[k + 1, j] = Gp[k, j]

    # Cost: sum_k q_y (ey[k]-ref)^2 + q_psi ep[k]^2
    #      + sum_j r (u[j] - u_ff[j])^2 + r_rate (u[j]-u[j-1])^2
    # with u[-1] = steer_prev, u_ff[j] = atan(L * kappa[j])
    uff = np.arctan(L * kappa)

    # H, g for 0.5 u^T H u + g^T u
    H = np.zeros((N, N))
    g = np.zeros(N)

    # tracking terms (skip k=0, only predicted states)
    for k in range(1, N + 1):
        # ey[k] = ey_free[k] + Gy[k] @ u
        # ep[k] = ep_free[k] + Gp[k] @ u
        H += q_y * np.outer(Gy[k], Gy[k]) + q_psi * np.outer(Gp[k], Gp[k])
        g += q_y * (ey[k] - ref) * Gy[k] + q_psi * ep[k] * Gp[k]

    # input cost around feed-forward
    H += r * np.eye(N)
    g += r * (0.0 - uff)          # 0.5 r ||u - uff||^2 → g contribution -r uff (and H += r I already)

    # rate cost: 0.5 r_rate sum (u[j] - u[j-1])^2 , u[-1]=steer_prev
    # expand: (u0 - sp)^2 + (u1-u0)^2 + ... 
    H[0, 0] += r_rate
    g[0] += r_rate * (0.0 - steer_prev)   # from (u0 - sp)^2
    for j in range(1, N):
        H[j, j] += r_rate
        H[j - 1, j - 1] += r_rate
        H[j, j - 1] -= r_rate
        H[j - 1, j] -= r_rate

    # Projected gradient
    # step size 1 / λ_max(H)
    try:
        lam = float(np.linalg.eigvalsh(H).max())
    except np.linalg.LinAlgError:
        lam = float(np.trace(H)) + 1.0
    step = 1.0 / max(lam, 1e-9)

    u = np.zeros(N) if warm is None else np.asarray(warm, float).copy()
    if u.size != N:
        u = np.zeros(N)
    du_max = max_rate * dt

    def project(u_vec):
        out = u_vec.copy()
        # sequential rate + box projection
        out[0] = np.clip(out[0], steer_prev - du_max, steer_prev + du_max)
        out[0] = np.clip(out[0], -max_steer, max_steer)
        for j in range(1, N):
            out[j] = np.clip(out[j], out[j - 1] - du_max, out[j - 1] + du_max)
            out[j] = np.clip(out[j], -max_steer, max_steer)
        return out

    u = project(u)
    for _ in range(int(iters)):
        grad = H @ u + g
        u = project(u - step * grad)

    # reconstruct trajectories with the solved u
    ey[0], ep[0] = float(e_y), float(e_psi)
    for k in range(N):
        ey[k + 1] = ey[k] + Adt * ep[k]
        ep[k + 1] = ep[k] + Bpsi * u[k] - kap_term[k]

    cost = 0.5 * float(u @ (H @ u) + 2 * g @ u)
    info = {"u": u, "e_y": ey, "e_psi": ep, "cost": cost}
    return float(u[0]), info
    # END BONUS


def safety_filter(steer: float, accel: float, v: float, gap=None, v_lead: float = 0.0, a_lat_max: float = 3.0,
                  ttc_min: float = 3.0, d0: float = 5.0, a_brake: float = -6.0, wheelbase: float = WHEELBASE):
    """Last layer before the actuators: change the command only when it is unsafe."""
    # BEGIN BONUS
    L = float(wheelbase)
    v = float(v)
    steer = float(steer)
    accel = float(accel)

    # 1. Lateral clamp: a_lat = v² tan(δ) / L  ≤ a_lat_max
    lat_clamped = False
    if v > 0.5:
        max_delta = math.atan(a_lat_max * L / (v * v))
        if abs(steer) > max_delta:
            steer = math.copysign(max_delta, steer)
            lat_clamped = True
    else:
        # very low speed: no useful lateral limit
        pass

    # 2. Longitudinal TTC brake
    ttc = float("inf")
    brake = False
    if gap is not None:
        closing = v - float(v_lead)
        if closing > 1e-3:
            ttc = float(gap) / closing
            if ttc < ttc_min:
                # deceleration that stops the closing before d0
                denom = 2.0 * max(float(gap) - d0, 0.5)
                a_ttc = -(closing ** 2) / denom
                # never weaker than the planner's command (more negative wins)
                if a_ttc < accel:
                    accel = a_ttc
                    brake = True

    info = {"lat_clamped": lat_clamped, "ttc": ttc, "brake": brake}
    return float(steer), float(accel), info
