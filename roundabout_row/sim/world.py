"""A top-down world for the roundabout scenario: the example track, one human-driven car and the RoboCar.

It produces what the car's sensors would: a LaserScan ray-cast against the human car and the
room walls, and the image rows where the yield line and exit mark would appear. The RoboCar
moves along a fixed path at whatever speed the controller commands, so the simulation tests
the decisions and speeds, not the steering.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

TAU = 2 * math.pi
DEG = math.pi / 180
R_IN, R_OUT, R_MID = 0.95, 1.65, 1.3
LANE_W, CAR_L, CAR_W = 0.7, 0.5, 0.28
A_ENTRY = -math.pi / 2                 # world frame: entry at the bottom, traffic counter-clockwise
LINE_R = R_OUT + 0.05                   # yield line radius
LIDAR_FWD = CAR_L / 2 - 0.20            # LiDAR is 0.20 m behind the front bumper
ROOM = 3.6                              # walls of a square room, metres from the centre
EXITS = {"right": 0.0, "top": 90 * DEG, "left": 180 * DEG}


def _mod(a: float) -> float:
    return a % TAU


@dataclass
class Path:
    xy: np.ndarray
    s: np.ndarray
    s_line: float
    s_join: float
    s_leave: float
    s_zone: float

    @property
    def total(self) -> float:
        return float(self.s[-1])

    def at(self, sq: float) -> Tuple[float, float, float]:
        i = int(np.clip(np.searchsorted(self.s, sq) - 1, 0, len(self.s) - 2))
        f = float(np.clip((sq - self.s[i]) / max(self.s[i + 1] - self.s[i], 1e-9), 0, 1))
        p0, p1 = self.xy[i], self.xy[i + 1]
        return (p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]), math.atan2(p1[1] - p0[1], p1[0] - p0[0]))


def build_path(exit_a: float, zone: float = 25 * DEG) -> Path:
    pts: List[Tuple[float, float]] = []

    def ring_pt(a, r=R_MID):
        return (r * math.cos(a), r * math.sin(a))

    def tan(a):
        return (-math.sin(a), math.cos(a))

    def bez(p0, p1, p2, p3, n=60):
        for i in range(1, n + 1):
            t = i / n
            u = 1 - t
            pts.append(tuple(u ** 3 * p0[k] + 3 * u * u * t * p1[k] + 3 * u * t * t * p2[k] + t ** 3 * p3[k] for k in range(2)))

    y = -(ROOM - 0.3)
    while y < -LINE_R:
        pts.append((0.0, y))
        y += 0.02
    pts.append((0.0, -LINE_R))
    i_line = len(pts) - 1
    a_join = A_ENTRY + 35 * DEG
    j, tj = ring_pt(a_join), tan(a_join)
    bez((0.0, -LINE_R), (0.0, -LINE_R + 0.35), (j[0] - 0.4 * tj[0], j[1] - 0.4 * tj[1]), j)
    i_join = len(pts) - 1
    a_leave = exit_a - 35 * DEG
    a = a_join + DEG
    while a < a_leave:
        pts.append(ring_pt(a))
        a += DEG
    pts.append(ring_pt(a_leave))
    i_leave = len(pts) - 1
    q0, tq, rad = ring_pt(a_leave), tan(a_leave), (math.cos(exit_a), math.sin(exit_a))
    q3 = (LINE_R * rad[0], LINE_R * rad[1])
    bez(q0, (q0[0] + 0.4 * tq[0], q0[1] + 0.4 * tq[1]), (q3[0] - 0.35 * rad[0], q3[1] - 0.35 * rad[1]), q3)
    r = LINE_R + 0.02
    while r < ROOM - 0.2:
        pts.append((r * rad[0], r * rad[1]))
        r += 0.02
    xy = np.array(pts)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])
    i_zone = i_join
    for i in range(i_line, i_join + 1):
        if math.atan2(xy[i, 1], xy[i, 0]) >= A_ENTRY + zone:
            i_zone = i
            break
    return Path(xy, s, float(s[i_line]), float(s[i_join]), float(s[i_leave]), float(s[i_zone]))


@dataclass
class Human:
    a: float = A_ENTRY - 2.2
    v: float = 1.0
    target: float = 1.0
    random: bool = False
    next_change: float = 0.0


@dataclass
class Ego:
    s: float = 0.3
    v: float = 0.0
    crossed_t: Optional[float] = None
    stop_t: Optional[float] = None
    hit: bool = False
    braked: bool = False
    out_t: Optional[float] = None


@dataclass
class Stats:
    entries: int = 0
    collisions: int = 0
    violations: int = 0
    stuck: int = 0
    waits: List[float] = field(default_factory=list)
    min_sep: float = float("inf")


class World:
    def __init__(self, exit_name: str = "left", seed: int = 0, lidar_noise: float = 0.01, beams: int = 450):
        self.path = build_path(EXITS[exit_name])
        self.rng = np.random.default_rng(seed)
        self.lidar_noise = lidar_noise
        self.beams = beams
        self.t = 0.0
        self.human = Human()
        self.ego = Ego(v=0.8)
        self.stats = Stats()
        self.respawn_at: Optional[float] = None
        self.events: List[str] = []

    # ---- geometry helpers
    def ego_pose(self) -> Tuple[float, float, float]:
        return self.path.at(self.ego.s)

    def human_pose(self) -> Tuple[float, float, float]:
        a = self.human.a
        return R_MID * math.cos(a), R_MID * math.sin(a), a + math.pi / 2

    def ego_front(self) -> float:
        return self.ego.s + CAR_L / 2

    def ego_in_lane(self) -> bool:
        x, y, _ = self.ego_pose()
        return math.hypot(x, y) < R_OUT + 0.1

    def t_clear(self, cruise: float, accel: float, lag: float = 0.1) -> float:
        """Time from standstill (front at the line) until the rear is past the conflict zone."""
        dist = self.path.s_zone - self.path.s_line + CAR_L
        v = cmd = x = t = 0.0
        dt = 1 / 240
        while x < dist:
            cmd = min(cruise, cmd + accel * dt)
            v += (cmd - v) * min(1.0, dt / lag)
            x += v * dt
            t += dt
        return t

    # ---- sensors
    def scan(self) -> Tuple[np.ndarray, float, float]:
        """LaserScan ranges, angle_min, angle_increment in the LiDAR frame (counter-clockwise, 0 = forward)."""
        ex, ey, eh = self.ego_pose()
        ox, oy = ex + LIDAR_FWD * math.cos(eh), ey + LIDAR_FWD * math.sin(eh)
        inc = TAU / self.beams
        ang = eh + np.arange(self.beams) * inc
        dx, dy = np.cos(ang), np.sin(ang)
        segs = list(self._room_segments()) + list(self._car_segments(*self.human_pose()))
        best = np.full(self.beams, np.inf)
        for (ax, ay), (bx, by) in segs:
            sx, sy = bx - ax, by - ay
            den = dx * sy - dy * sx
            with np.errstate(divide="ignore", invalid="ignore"):
                tr = ((ax - ox) * sy - (ay - oy) * sx) / den
                us = ((ax - ox) * dy - (ay - oy) * dx) / den
            ok = (np.abs(den) > 1e-12) & (tr > 0) & (us >= 0) & (us <= 1)
            best = np.where(ok & (tr < best), tr, best)
        noisy = best + self.rng.normal(0, self.lidar_noise, self.beams)
        return np.where(np.isfinite(best), noisy, np.inf), 0.0, inc

    @staticmethod
    def _room_segments():
        c = [(-ROOM, -ROOM), (ROOM, -ROOM), (ROOM, ROOM), (-ROOM, ROOM)]
        return [(c[i], c[(i + 1) % 4]) for i in range(4)]

    @staticmethod
    def _car_segments(x, y, h):
        ch, sh = math.cos(h), math.sin(h)
        pts = [(x + ch * u - sh * w, y + sh * u + ch * w) for u, w in
               ((CAR_L / 2, CAR_W / 2), (-CAR_L / 2, CAR_W / 2), (-CAR_L / 2, -CAR_W / 2), (CAR_L / 2, -CAR_W / 2))]
        return [(pts[i], pts[(i + 1) % 4]) for i in range(4)]

    def yield_line_row(self) -> Optional[float]:
        """Where the orange band would sit in the image: row 0.85 at the line, higher up when farther away."""
        d = self.path.s_line - self.ego_front()
        if self.ego.s > self.path.s_join or not (-0.15 < d < 1.0):
            return None
        return min(1.0, 0.85 - 0.5 * (d - 0.05))   # stop_row is reached 5 cm before the line

    def exit_mark_row(self) -> Optional[float]:
        d = self.path.s_leave - self.ego_front()
        if self.ego_front() < self.path.s_line or not (-0.1 < d < 1.0):
            return None
        return min(1.0, 0.85 - 0.5 * d)

    # ---- dynamics
    def step(self, dt: float, ego_speed_cmd: float, controller_done: bool = False) -> bool:
        """Advance dt seconds. Returns True when a new RoboCar has just been spawned."""
        self.t += dt
        t, h, e = self.t, self.human, self.ego
        if h.random and t >= h.next_change:
            if self.rng.random() < 0.18:
                h.target, h.next_change = 0.0, t + 1 + 2 * self.rng.random()
            else:
                h.target = float(self.rng.choice([0.4, 0.7, 1.0, 1.3, 1.7]))
                h.next_change = t + 2 + 3 * self.rng.random()

        if self.respawn_at is not None:
            self._move_human(dt, h.target)
            if t >= self.respawn_at:
                self.ego, self.respawn_at = Ego(v=0.8), None
                return True
            return False

        ex, ey, _ = self.ego_pose()
        hx, hy, _ = self.human_pose()
        cmd = h.target
        if self.ego_front() > self.path.s_line and self.ego_in_lane():
            ahead = _mod(math.atan2(ey, ex) - h.a)
            if ahead < math.pi:                      # the RoboCar is ahead of the human car
                v_back = max(0.0, (R_MID * ahead - CAR_L - 0.3) / 0.6)
                if v_back < cmd:
                    if h.v - v_back > 0.15 and e.crossed_t is not None and t - e.crossed_t < 3 and not e.braked:
                        e.braked = True
                        self.stats.violations += 1
                        self.events.append(f"t={t:.1f}s human car had to brake for the RoboCar")
                    cmd = v_back
        self._move_human(dt, cmd)

        e.v += (ego_speed_cmd - e.v) * min(1.0, dt / 0.1)
        if ego_speed_cmd == 0.0 and e.v < 0.01:
            e.v = 0.0
        front_before = self.ego_front()
        e.s = min(self.path.total, e.s + e.v * dt)
        if e.stop_t is None and e.v == 0.0 and abs(self.path.s_line - self.ego_front()) < 0.2:
            e.stop_t = t
        if front_before <= self.path.s_line < self.ego_front():
            e.crossed_t = t
            if e.stop_t is not None:
                self.stats.waits.append(t - e.stop_t)

        sep = math.hypot(ex - hx, ey - hy)
        self.stats.min_sep = min(self.stats.min_sep, sep)
        if sep < 0.45 and not e.hit:
            e.hit = True
            self.stats.collisions += 1
            self.events.append(f"t={t:.1f}s COLLISION")

        finished = e.s >= self.path.total - 0.05
        stopped_outside = controller_done and e.v == 0.0 and not self.ego_in_lane()
        if finished or stopped_outside:
            self.stats.entries += 1
            self.respawn_at = t + 1.2
        elif controller_done and self.ego_in_lane():
            e.out_t = e.out_t if e.out_t is not None else t
            if t - e.out_t > 10:
                self.stats.stuck += 1
                self.events.append(f"t={t:.1f}s RoboCar stopped inside the ring")
                self.respawn_at = t + 1.2
        return False

    def _move_human(self, dt: float, cmd: float) -> None:
        h = self.human
        h.v = min(cmd, h.v + 1.5 * dt) if cmd > h.v else max(cmd, h.v - 6.0 * dt)
        h.a = _mod(h.a + h.v / R_MID * dt)
