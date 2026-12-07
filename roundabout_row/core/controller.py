"""The right-of-way state machine: approach, yield, merge, follow, exit.

Pure Python, no ROS. The ROS node, the scenario simulator and the tests all drive this same
class, so what you test in simulation is what runs on the car.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .follow import follow_speed
from .geometry import Ring, front_clearance, lead_distance, remaining_angles
from .tracker import Estimate, RingTracker, should_go

APPROACH, YIELD, MERGE, FOLLOW, EXIT, DONE = "APPROACH", "YIELD", "MERGE", "FOLLOW", "EXIT", "DONE"


@dataclass
class ControllerConfig:
    # speeds (m/s) and limits (m/s^2)
    cruise: float = 0.8
    creep: float = 0.3                # speed once the yield line is close
    accel: float = 1.0
    decel: float = 3.0
    # image rows (0 = top, 1 = bottom); stop_row arms the off-screen stop behavior
    slow_row: float = 0.60
    stop_row: float = 0.85
    yield_line_extra_creep_s: float = 0.0
    settle_time: float = 0.3          # stand still this long before trusting the LiDAR transform
    # gap rule
    t_clear: float = 1.8              # s, standstill at the line to clear of the zone: measure it
    margin: float = 0.5               # s
    ok_scans: int = 3                 # "go" scans in a row before entering
    rolling_entry: bool = False       # enter without stopping (needs a valid transform while moving)
    commit_time: float = 0.3          # s after the go during which a "wait" still aborts
    merge_dist: float = 1.0           # m driven after the go until we count as circulating
    merge_steer: float = 0.0          # fixed steering while merging (0 = use the lane follower)
    merge_steer_time: float = 0.8
    # lane following (course convention: positive steering = right)
    entry_exit_kp: float = 0.8
    entry_exit_ki: float = 0.0
    entry_exit_kd: float = 0.0
    ring_kp: float = 0.8
    ring_ki: float = 0.0
    ring_kd: float = 0.0
    approach_centroid_steering: bool = True
    approach_centroid_target: float = 0.0
    merge_centroid_target: float = 0.0
    ring_centroid_target: float = 0.0
    exit_centroid_target: float = 0.0
    ring_feedforward: float = -0.25   # constant left steer on the counter-clockwise ring
    # following
    gap0: float = 0.35
    headway: float = 0.8
    follow_during_exit: bool = True
    lead_min_points: int = 3
    # exit
    min_exit_time: float = 1.2        # s after the go before the exit mark counts
    exit_row: float = 0.70
    exit_steer: float = 0.6
    exit_turn_time: float = 1.0
    exit_run_dist: float = 1.6        # m driven after the exit mark until we stop
    # safety
    front_stop: float = 0.15          # m of bumper clearance that forces a stop
    lidar_to_front: float = 0.20
    half_width: float = 0.15
    observe_only: bool = False        # wait at the line forever (data collection for hindsight labels)
    policy_threshold: float = 0.7     # a learned model must give at least this P(safe) to allow a go; pick it from the training table


@dataclass
class Perception:
    """Everything the controller reads in one tick. None means "not seen"."""

    t: float
    scan_xy: Optional[np.ndarray] = None   # a new LiDAR scan in the car frame, or None if no new scan
    centroid: Optional[float] = None       # legacy single-centroid input used by the simulator
    entry_exit_centroid: Optional[float] = None
    ring_centroid: Optional[float] = None
    yield_line: Optional[float] = None     # image row of the orange band
    exit_mark: Optional[float] = None      # image row of the exit-mark band
    enabled: bool = True                   # hold-to-run button
    policy_p_safe: Optional[float] = None  # optional learned model; it can only veto


@dataclass
class _PIDMemory:
    err_prev: Optional[float] = None
    integral: float = 0.0


@dataclass
class Command:
    speed: float
    steering: float
    state: str
    go: Optional[bool] = None
    estimate: Optional[Estimate] = None
    lead: Optional[float] = None
    note: Optional[str] = None
    stopped_by: Optional[str] = None


@dataclass
class _Memory:
    state: str = APPROACH
    state_t: float = 0.0
    exit_turn_elapsed: float = 0.0
    go_t: Optional[float] = None
    stop_t: Optional[float] = None
    ok: int = 0
    go: bool = False
    est: Optional[Estimate] = None
    lead: Optional[float] = None
    front: Optional[float] = None
    speed: float = 0.0
    dist: float = 0.0                 # distance driven, integrated from our own speed command
    go_dist: float = 0.0
    exit_dist: float = 0.0
    last_t: Optional[float] = None
    entry_exit_pid: _PIDMemory = field(default_factory=_PIDMemory)
    ring_pid: _PIDMemory = field(default_factory=_PIDMemory)
    steer: float = 0.0
    yield_line_near_bottom: bool = False
    yield_line_lost_t: Optional[float] = None
    notes: list = field(default_factory=list)


class RightOfWayController:
    def __init__(self, cfg: ControllerConfig = None, ring: Ring = None, gap_model=None):
        self.cfg = cfg or ControllerConfig()
        self.ring = ring or Ring()
        self.gap_model = gap_model
        self.tracker = RingTracker(self.ring)
        self.reset()

    def reset(self, t: float = 0.0) -> None:
        self.m = _Memory(state_t=t)
        self.tracker.reset()

    @property
    def state(self) -> str:
        return self.m.state

    def _goto(self, state: str, t: float, note: str) -> None:
        self.m.state, self.m.state_t = state, t
        self.m.notes.append(note)

    def _tracking(self, t: float) -> bool:
        m = self.m
        if m.state == YIELD:
            return m.stop_t is not None
        if m.state == MERGE:
            return m.go_t is not None and t - m.go_t < self.cfg.commit_time   # can still abort
        return self.cfg.rolling_entry and m.state == APPROACH

    def _centroid_for_state(self, p: Perception) -> Optional[float]:
        if p.entry_exit_centroid is None and p.ring_centroid is None:
            return p.centroid
        if self.m.state in (MERGE, FOLLOW):
            return p.ring_centroid
        if self.m.state in (APPROACH, YIELD, EXIT):
            return p.entry_exit_centroid
        return None

    def _lane_steer(self, centroid: Optional[float], dt: float, feedforward: float,
                    centroid_target: float, pid: _PIDMemory, kp: float, ki: float, kd: float) -> float:
        if centroid is None:
            pid.err_prev = None
            return self.m.steer
        error = centroid - centroid_target
        de = 0.0 if pid.err_prev is None or dt <= 0 else (error - pid.err_prev) / dt
        pid.err_prev = error

        integral = pid.integral + error * max(0.0, dt)
        raw = kp * error + ki * integral + kd * de + feedforward
        if -1.0 <= raw <= 1.0 or (raw > 1.0 and error < 0.0) or (raw < -1.0 and error > 0.0):
            pid.integral = integral
            raw = kp * error + ki * pid.integral + kd * de + feedforward
        return float(np.clip(raw, -1.0, 1.0))

    def _decide(self) -> bool:
        cfg, est = self.cfg, self.m.est
        go = should_go(est, self.ring, cfg.t_clear, cfg.margin)
        if go and self.gap_model is not None and est.phi is not None:
            go = self.gap_model.p_safe(est.gap_s(self.ring), est.speed(self.ring), est.phi) >= cfg.policy_threshold
        return go

    def step(self, p: Perception) -> Command:
        cfg, m, t = self.cfg, self.m, p.t
        state_at_start, speed_at_start = m.state, m.speed
        dt = 0.0 if m.last_t is None else max(0.0, t - m.last_t)
        m.last_t = t
        m.notes = []

        # 1. perception from a new scan
        new_estimate = False
        if p.scan_xy is not None:
            m.front = front_clearance(p.scan_xy, cfg.lidar_to_front, cfg.half_width)
            m.lead = lead_distance(p.scan_xy, self.ring, cfg.lidar_to_front,
                                   min_points=cfg.lead_min_points)
            if self._tracking(t):
                m.est = self.tracker.update(t, remaining_angles(p.scan_xy, self.ring))
                new_estimate = True
        if new_estimate:
            m.go = self._decide() and not cfg.observe_only
            m.ok = m.ok + 1 if m.go else 0

        # 2. state machine
        target = cfg.cruise
        steer_ff = 0.0
        since_go = None if m.go_t is None else t - m.go_t
        if m.state == APPROACH:
            if cfg.rolling_entry and m.ok >= cfg.ok_scans and p.yield_line is not None and p.yield_line >= cfg.slow_row:
                m.go_t, m.go_dist = t, m.dist
                self._goto(MERGE, t, f"rolling entry: gap {self._gap_text()}")
            elif m.yield_line_near_bottom:
                if p.yield_line is None:
                    if m.yield_line_lost_t is None:
                        m.yield_line_lost_t = t
                    if t - m.yield_line_lost_t + 1e-9 >= cfg.yield_line_extra_creep_s:
                        target = 0.0
                        self._goto(YIELD, t, "yield line left the camera view")
                        m.stop_t, m.ok = None, 0
                        self.tracker.reset()
                    else:
                        target = cfg.creep
                else:
                    m.yield_line_lost_t = None
                    target = cfg.creep
            elif p.yield_line is not None and p.yield_line >= cfg.stop_row:
                m.yield_line_near_bottom = True
                target = cfg.creep
            elif p.yield_line is not None and p.yield_line >= cfg.slow_row:
                target = cfg.creep
        elif m.state == YIELD:
            target = 0.0
            if m.stop_t is None and m.speed <= 1e-3 and t - m.state_t >= cfg.settle_time:
                m.stop_t = t                         # standing still: LiDAR transform is valid from now
            if m.ok >= cfg.ok_scans:
                m.go_t, m.go_dist = t, m.dist
                self._goto(MERGE, t, f"go: gap {self._gap_text()} after waiting {t - m.state_t:.1f} s")
        elif m.state == MERGE:
            if since_go is not None and since_go < cfg.commit_time and new_estimate and not m.go:
                target = 0.0
                m.go_t = None
                self._goto(YIELD, t, "abort: gap closed before committing")
                m.stop_t, m.ok = None, 0
                self.tracker.reset()
            elif since_go is not None and m.dist - m.go_dist >= cfg.merge_dist:
                self._goto(FOLLOW, t, "circulating")
        if m.state in (MERGE, FOLLOW) and since_go is not None and since_go >= cfg.min_exit_time \
                and p.exit_mark is not None and p.exit_mark >= cfg.exit_row:
            self._goto(EXIT, t, "exit mark seen")
            m.exit_dist = m.dist
            m.exit_turn_elapsed = 0.0
        if m.state == EXIT and m.dist - m.exit_dist >= cfg.exit_run_dist:
            self._goto(DONE, t, "exited")
        if m.state == DONE:
            target = 0.0

        centroid = self._centroid_for_state(p)

        # 3. following stays on around the ring and through the exit turn. While merging the car is
        #    still turning onto the ring, the ring-centre assumption of lead_distance does not hold
        #    yet, and the front corridor check below covers it.
        exit_turn_active = (
            m.state == EXIT and m.exit_turn_elapsed + 1e-9 < cfg.exit_turn_time
        )
        following = m.state == FOLLOW or exit_turn_active
        if m.state == FOLLOW or (exit_turn_active and cfg.follow_during_exit):
            target = min(target, follow_speed(m.lead, cfg.cruise, cfg.gap0, cfg.headway))

        forced_merge_steer = (
            m.state == MERGE and cfg.merge_steer != 0.0
            and since_go is not None and since_go < cfg.merge_steer_time
        )

        # 4. steering
        if m.state == APPROACH and not cfg.approach_centroid_steering:
            steer = 0.0
        elif forced_merge_steer:
            steer = cfg.merge_steer
        elif exit_turn_active:
            steer = cfg.exit_steer
        else:
            if m.state == FOLLOW:
                steer_ff = cfg.ring_feedforward
            ring_pid = m.state in (MERGE, FOLLOW)
            centroid_target = {
                APPROACH: cfg.approach_centroid_target,
                YIELD: cfg.approach_centroid_target,
                MERGE: cfg.merge_centroid_target,
                FOLLOW: cfg.ring_centroid_target,
                EXIT: cfg.exit_centroid_target,
            }.get(m.state, 0.0)
            if ring_pid:
                steer = self._lane_steer(centroid, dt, steer_ff, centroid_target, m.ring_pid,
                                         cfg.ring_kp, cfg.ring_ki, cfg.ring_kd)
            else:
                steer = self._lane_steer(centroid, dt, steer_ff, centroid_target, m.entry_exit_pid,
                                         cfg.entry_exit_kp, cfg.entry_exit_ki, cfg.entry_exit_kd)
        m.steer = steer

        # 5. safety overrides
        stopped_by = None
        line_required = (
            (m.state == APPROACH and cfg.approach_centroid_steering)
            or (m.state == MERGE and not forced_merge_steer)
            or m.state == FOLLOW
            or (m.state == EXIT and not exit_turn_active)
        )
        if not p.enabled:
            target, stopped_by = 0.0, "hold-to-run released"
        elif line_required and centroid is None:
            target, stopped_by = 0.0, "steering line not detected"
        elif m.front is not None and m.front < cfg.front_stop and m.state != YIELD:
            target, stopped_by = 0.0, f"obstacle {m.front:.2f} m ahead"

        # 6. acceleration limits
        if target > m.speed:
            m.speed = min(target, m.speed + cfg.accel * dt)
        else:
            m.speed = max(target, m.speed - cfg.decel * dt)
        if target == 0.0 and m.speed < 0.05:
            m.speed = 0.0
        m.dist += m.speed * dt
        if (state_at_start == EXIT and m.state == EXIT and exit_turn_active
                and speed_at_start > 0.02):
            m.exit_turn_elapsed += dt

        return Command(speed=m.speed, steering=steer, state=m.state, go=m.go if self._tracking(t) else None,
                       estimate=m.est, lead=m.lead if following else None,
                       note="; ".join(m.notes) or None, stopped_by=stopped_by)

    def _gap_text(self) -> str:
        est = self.m.est
        if est is None:
            return "?"
        g = est.gap_s(self.ring)
        return "ring empty" if est.phi is None else ("car stopped" if g == float("inf") else f"{g:.1f} s")
