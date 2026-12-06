"""Tests for the decision logic. No ROS needed: python -m pytest test"""
import math

import numpy as np
import pytest

from roundabout_row.core import (APPROACH, DONE, EXIT, FOLLOW, MERGE, YIELD, ControllerConfig, Perception,
                                 RightOfWayController, Ring, RingTracker, follow_speed, front_clearance,
                                 lead_distance, remaining_angles, scan_to_xy, should_go, zone_busy)
from roundabout_row.core.hindsight import GapModel, hindsight_labels, train
from roundabout_row.core.vision import centroid_from_mask

RING = Ring()


def car_points(ring_angle_deg, ring=RING, n=12, seed=0):
    """LiDAR returns from a car on the lane centre, given its angle around the ring centre."""
    a = math.radians(ring_angle_deg)
    c = np.array([ring.cx + ring.r_mid * math.cos(a), ring.cy + ring.r_mid * math.sin(a)])
    return c + np.random.default_rng(seed).normal(0, 0.03, (n, 2))


def wall():
    return np.column_stack([np.linspace(-1, 4, 60), np.full(60, 2.6)])


# ---------------------------------------------------------------- geometry

def test_default_ring_puts_the_lidar_outside_the_lane():
    assert RING.cx - RING.r_out > 0.2, "the car must be stopped before the circulating lane"


def test_scan_to_xy_handles_offset_and_clockwise_drivers():
    xy = scan_to_xy([1.0, 2.0], angle_min=0.0, angle_increment=math.pi / 2)
    assert np.allclose(xy, [[1, 0], [0, 2]], atol=1e-9)
    xy = scan_to_xy([1.0, 2.0], 0.0, math.pi / 2, clockwise=True)
    assert np.allclose(xy, [[1, 0], [0, -2]], atol=1e-9)
    xy = scan_to_xy([1.0], 0.0, 0.1, yaw_offset=math.pi)
    assert np.allclose(xy, [[-1, 0]], atol=1e-9)


def test_scan_to_xy_drops_invalid_ranges():
    xy = scan_to_xy([float("inf"), float("nan"), 0.01, 1.0], 0.0, 0.1)
    assert len(xy) == 1


@pytest.mark.parametrize("ring_deg, phi_deg", [(90, 90), (170, 10), (200, 340), (260, 280)])
def test_remaining_angle_of_a_car(ring_deg, phi_deg):
    phis = remaining_angles(np.vstack([car_points(ring_deg), wall()]), RING)
    assert len(phis) == 1
    assert math.degrees(phis[0]) == pytest.approx(phi_deg, abs=3)


def test_walls_and_empty_scans_give_no_cars():
    assert remaining_angles(wall(), RING) == []
    assert remaining_angles(np.zeros((0, 2)), RING) == []


def test_two_cars_are_two_clusters():
    phis = remaining_angles(np.vstack([car_points(90), car_points(270, seed=1)]), RING)
    assert len(phis) == 2


def test_zone_busy_on_both_sides_of_the_entry():
    assert zone_busy([math.radians(10)], RING)
    assert zone_busy([math.radians(350)], RING)
    assert not zone_busy([math.radians(90)], RING)


def test_lead_distance_on_the_ring():
    # car on the lane centre heading counter-clockwise: ring centre r_mid to its left
    ring = RING
    arc = 1.0                                       # lead car's rear 1.0 m ahead along the lane
    a = -math.pi / 2 + arc / ring.r_mid
    pts = np.array([[ring.r_mid * math.cos(a), ring.r_mid + ring.r_mid * math.sin(a)]] * 5)
    assert lead_distance(pts, ring, lidar_to_front=0.2) == pytest.approx(0.8, abs=0.01)
    assert lead_distance(np.zeros((0, 2)), ring) is None


@pytest.mark.parametrize(("num_returns", "min_points", "detected"), [
    (1, 1, True),
    (2, 2, True),
    (2, 3, False),
])
def test_lead_distance_minimum_returns_is_configurable(num_returns, min_points, detected):
    arc = 0.8
    a = -math.pi / 2 + arc / RING.r_mid
    point = [RING.r_mid * math.cos(a), RING.r_mid + RING.r_mid * math.sin(a)]
    pts = np.array([point] * num_returns)

    lead = lead_distance(pts, RING, lidar_to_front=0.2, min_points=min_points)

    if detected:
        assert lead == pytest.approx(arc - 0.2, abs=0.01)
    else:
        assert lead is None


def test_controller_uses_configured_lead_return_count():
    cfg = ControllerConfig(cruise=0.8, gap0=0.35, headway=0.8,
                           lead_min_points=1, lidar_to_front=0.2, decel=3.0)
    ctrl = RightOfWayController(cfg, RING)
    ctrl.m.state = FOLLOW
    ctrl.m.speed = 0.5
    ctrl.m.last_t = 0.0

    arc = 0.7
    a = -math.pi / 2 + arc / RING.r_mid
    point = np.array([[RING.r_mid * math.cos(a),
                       RING.r_mid + RING.r_mid * math.sin(a)]])
    cmd = ctrl.step(Perception(t=0.1, scan_xy=point, centroid=0.0))

    assert cmd.lead == pytest.approx(arc - cfg.lidar_to_front, abs=0.01)
    assert cmd.speed == pytest.approx(0.2)


def test_front_clearance_corridor():
    pts = np.array([[0.5, 0.0], [0.3, 0.5]])
    assert front_clearance(pts, lidar_to_front=0.2) == pytest.approx(0.3)
    assert front_clearance(np.array([[0.3, 0.5]])) is None


# ---------------------------------------------------------------- tracker and gap rule

def feed(tracker, phi0_deg, speed, scans=15, dt=0.1, noise_deg=0.0, seed=0):
    rng = np.random.default_rng(seed)
    est = None
    for i in range(scans):
        phi = math.radians(phi0_deg) - speed / RING.r_mid * dt * i + math.radians(noise_deg) * rng.normal()
        est = tracker.update(i * dt, [phi % (2 * math.pi)])
    return est


def test_tracker_estimates_speed():
    est = feed(RingTracker(RING), 180, 1.0, scans=20)
    assert est.ready
    assert est.speed(RING) == pytest.approx(1.0, rel=0.05)


def test_tracker_speed_survives_the_wrap_through_our_entry():
    est = feed(RingTracker(RING), 20, 1.0, scans=20)      # passes phi = 0 halfway through
    assert est.speed(RING) == pytest.approx(1.0, rel=0.05)


def test_tracker_restarts_on_an_impossible_jump():
    t = RingTracker(RING)
    feed(t, 180, 1.0, scans=10)
    est = t.update(1.0, [math.radians(60)])
    assert est.track_scans == 1 and not est.ready


def test_tracker_needs_warmup():
    est = feed(RingTracker(RING, warmup=5), 180, 1.0, scans=3)
    assert not est.ready


def test_empty_ring_allows_go_after_warmup():
    t = RingTracker(RING)
    for i in range(5):
        est = t.update(i * 0.1, [])
    assert should_go(est, RING, t_clear=1.8, margin=0.5)


@pytest.mark.parametrize("phi0, speed, expected", [
    (90, 1.0, False),     # 2.0 s away, needs 2.3 s
    (280, 1.0, True),     # 6.4 s away
    (280, 3.0, False),    # 2.1 s away
    (10, 1.0, False),     # in the zone
])
def test_gap_rule(phi0, speed, expected):
    est = feed(RingTracker(RING), phi0 + speed / RING.r_mid * 0.1 * 14 * 180 / math.pi, speed)
    assert should_go(est, RING, t_clear=1.8, margin=0.5) is expected


def test_stopped_car_blocks_only_within_a_quarter_lap():
    near = feed(RingTracker(RING), 60, 0.0)
    far = feed(RingTracker(RING), 200, 0.0)
    assert not should_go(near, RING, 1.8, 0.5)
    assert should_go(far, RING, 1.8, 0.5)


def test_follow_speed():
    assert follow_speed(None, 0.8) == 0.8
    assert follow_speed(0.2, 0.8) == 0.0
    assert follow_speed(0.35 + 0.4, 0.8, headway=0.8) == pytest.approx(0.5)
    assert follow_speed(5.0, 0.8) == 0.8


def test_centroid_from_mask_returns_line_error_or_none():
    mask = np.zeros((100, 100), dtype=np.uint8)
    mask[55:95, 60:65] = 255

    assert centroid_from_mask(mask, camera_centerline=0.5, crop_width=1.0,
                              roi_top=0.5, roi_bottom=0.95,
                              min_row_pixels=3, min_valid_rows=5) == pytest.approx(0.24)
    assert centroid_from_mask(np.zeros_like(mask), camera_centerline=0.5,
                              crop_width=1.0, roi_top=0.5, roi_bottom=0.95,
                              min_row_pixels=3, min_valid_rows=5) is None


@pytest.mark.parametrize(("state", "expected"), [
    (APPROACH, 0.1),
    (MERGE, 0.1),
    (FOLLOW, 0.0),
    (EXIT, 0.1),
])
def test_stage_specific_centroid_targets(state, expected):
    cfg = ControllerConfig(entry_exit_kp=1.0, ring_kp=1.0, ring_feedforward=0.0,
                           approach_centroid_target=-0.1, merge_centroid_target=-0.1,
                           ring_centroid_target=0.0, exit_centroid_target=-0.1)
    ctrl = RightOfWayController(cfg, RING)
    ctrl.m.state = state
    ctrl.m.state_t = 0.0
    if state == EXIT:
        ctrl.m.exit_turn_elapsed = cfg.exit_turn_time

    cmd = ctrl.step(Perception(t=2.0, centroid=0.0))

    assert cmd.steering == pytest.approx(expected)


@pytest.mark.parametrize(("state", "expected"), [
    (APPROACH, -0.2),
    (MERGE, 0.3),
    (FOLLOW, 0.3),
    (EXIT, -0.2),
])
def test_controller_selects_centroid_by_state(state, expected):
    cfg = ControllerConfig(entry_exit_kp=1.0, ring_kp=1.0, ring_feedforward=0.0)
    ctrl = RightOfWayController(cfg, RING)
    ctrl.m.state = state
    ctrl.m.state_t = 0.0
    if state == EXIT:
        ctrl.m.exit_turn_elapsed = cfg.exit_turn_time

    cmd = ctrl.step(Perception(t=2.0, entry_exit_centroid=-0.2, ring_centroid=0.3))

    assert cmd.steering == pytest.approx(expected)


def test_entry_exit_and_ring_use_independent_pid_gains_and_history():
    cfg = ControllerConfig(entry_exit_kp=0.5, entry_exit_ki=0.2, entry_exit_kd=0.0,
                           ring_kp=1.0, ring_ki=0.0, ring_kd=0.0,
                           ring_feedforward=0.0)
    ctrl = RightOfWayController(cfg, RING)

    approach = ctrl.step(Perception(t=1.0, entry_exit_centroid=0.2, ring_centroid=0.4))
    ctrl.m.state = FOLLOW
    ring = ctrl.step(Perception(t=2.0, entry_exit_centroid=0.2, ring_centroid=0.4))
    ctrl.m.state = APPROACH
    approach_again = ctrl.step(Perception(t=3.0, entry_exit_centroid=0.2, ring_centroid=0.4))

    assert approach.steering == pytest.approx(0.1)
    assert ring.steering == pytest.approx(0.4)
    assert approach_again.steering == pytest.approx(0.1 + 0.2 * 0.2)


@pytest.mark.parametrize(("enabled", "expected"), [(True, 0.3), (False, 0.0)])
def test_approach_centroid_steering_can_be_disabled(enabled, expected):
    cfg = ControllerConfig(approach_centroid_steering=enabled, entry_exit_kp=1.0,
                           entry_exit_ki=0.0, entry_exit_kd=0.0)
    ctrl = RightOfWayController(cfg, RING)

    cmd = ctrl.step(Perception(t=1.0, entry_exit_centroid=0.3))

    assert cmd.steering == pytest.approx(expected)


def test_stops_if_the_active_color_line_is_missing():
    ctrl = RightOfWayController(ControllerConfig(), RING)
    ctrl.m.state = FOLLOW
    ctrl.m.state_t = 0.0
    ctrl.m.last_t = 0.0
    ctrl.m.speed = 0.5

    cmd = ctrl.step(Perception(t=0.1, entry_exit_centroid=-0.2, ring_centroid=None))

    assert cmd.speed < 0.5
    assert cmd.stopped_by == "steering line not detected"


# ---------------------------------------------------------------- state machine

class Bench:
    """Feeds the controller a scripted world: a yield line, a car on the ring, an exit mark."""

    def __init__(self, cfg=None, car_deg=None, car_speed=0.0):
        self.ctrl = RightOfWayController(cfg or ControllerConfig(), RING)
        self.t = 0.0
        self.car_deg, self.car_speed = car_deg, car_speed
        self.yield_line, self.exit_mark, self.extra = None, None, None

    def scan(self):
        pts = [wall()]
        if self.car_deg is not None:
            pts.append(car_points(self.car_deg))
        if self.extra is not None:
            pts.append(self.extra)
        return np.vstack(pts)

    def tick(self, n=1, enabled=True):
        cmd = None
        for _ in range(n):
            self.t += 0.05
            new_scan = round(self.t / 0.05) % 2 == 0
            if self.car_deg is not None:
                self.car_deg += math.degrees(self.car_speed / RING.r_mid * 0.05)
            cmd = self.ctrl.step(Perception(t=self.t, scan_xy=self.scan() if new_scan else None, centroid=0.0,
                                            yield_line=self.yield_line, exit_mark=self.exit_mark, enabled=enabled))
        return cmd

    def approach_to_yield(self):
        self.yield_line = 0.9
        self.tick()
        self.yield_line = None


def test_stops_at_the_yield_line_and_waits_while_a_car_is_close():
    b = Bench(car_deg=130, car_speed=1.0)            # 50 degrees upstream, about 1.1 s away
    b.yield_line = 0.7
    assert b.tick(5).speed > 0
    b.yield_line = 0.9
    b.tick()
    b.yield_line = None
    cmd = b.tick(20)
    assert cmd.state == YIELD and cmd.speed == 0.0


def test_yield_line_dropout_stops_immediately_or_after_configured_creep():
    b = Bench()
    b.yield_line = 0.84
    assert b.tick().state == APPROACH
    b.yield_line = None
    assert b.tick().state == APPROACH

    b.yield_line = 0.9
    assert b.tick().state == APPROACH
    b.yield_line = None
    assert b.tick().state == YIELD

    b = Bench(ControllerConfig(yield_line_extra_creep_s=0.2))
    b.yield_line = 0.9
    assert b.tick().state == APPROACH
    b.yield_line = None
    assert b.tick(4).state == APPROACH
    assert b.tick().state == YIELD


def test_approach_creep_continues_without_centroid_when_steering_is_disabled():
    def controller_at_dropout(extra_creep_s):
        ctrl = RightOfWayController(ControllerConfig(
            approach_centroid_steering=False,
            yield_line_extra_creep_s=extra_creep_s,
        ), RING)
        ctrl.step(Perception(t=0.05, yield_line=0.9, centroid=None))
        return ctrl

    short = controller_at_dropout(0.1)
    long = controller_at_dropout(0.3)

    short.step(Perception(t=0.1, yield_line=None, centroid=None))
    long.step(Perception(t=0.1, yield_line=None, centroid=None))
    short_cmd = short.step(Perception(t=0.2, yield_line=None, centroid=None))
    long_cmd = long.step(Perception(t=0.2, yield_line=None, centroid=None))

    assert short_cmd.state == YIELD
    assert long_cmd.state == APPROACH
    assert long_cmd.speed > 0.0
    assert long_cmd.stopped_by is None


def test_forced_merge_steer_does_not_require_centroid():
    ctrl = RightOfWayController(ControllerConfig(merge_steer=0.4, merge_steer_time=0.1), RING)
    ctrl.m.state = MERGE
    ctrl.m.go_t = 0.0
    ctrl.m.last_t = 0.0

    forced_cmd = ctrl.step(Perception(t=0.05, centroid=None))
    after_forced_steer_cmd = ctrl.step(Perception(t=0.15, centroid=None))

    assert forced_cmd.steering == pytest.approx(0.4)
    assert forced_cmd.stopped_by is None
    assert forced_cmd.speed > 0.0
    assert after_forced_steer_cmd.stopped_by == "steering line not detected"


def test_goes_when_the_ring_is_empty():
    b = Bench()
    b.approach_to_yield()
    cmd = b.tick(40)
    assert cmd.state == MERGE and cmd.speed > 0


def test_needs_three_go_scans_after_warmup_and_settle():
    b = Bench()
    b.approach_to_yield()
    states = [b.tick().state for _ in range(40)]
    first_merge = states.index(MERGE)
    assert first_merge * 0.05 >= 0.3 + 0.1 * 6         # settle, then 7 scans: 5 warm-up, of which the last starts the 3 go scans


def test_abort_only_inside_the_commit_window():
    b = Bench()
    b.approach_to_yield()
    while b.tick().state != MERGE:
        pass
    b.car_deg, b.car_speed = 175, 0.5                # a car appears right at our entry
    cmd = b.tick(4)
    assert cmd.state == YIELD

    b = Bench()
    b.approach_to_yield()
    while b.tick().state != MERGE:
        pass
    b.yield_line = None
    b.tick(8)                                        # 0.4 s: past the 0.3 s commit window
    b.car_deg, b.car_speed = 175, 0.5
    assert b.tick(4).state == MERGE


def test_following_stays_on_while_exiting():
    cfg = ControllerConfig()
    b = Bench(cfg)
    b.approach_to_yield()
    while b.tick().state != MERGE:
        pass
    b.yield_line = None
    while b.tick().state != FOLLOW:
        pass
    b.tick(30)
    b.exit_mark = 0.8
    assert b.tick().state == EXIT
    # a stopped car 0.3 m ahead along the lane during the exit turn: we must stop
    a = -math.pi / 2 + (0.3 + cfg.lidar_to_front) / RING.r_mid
    b.extra = np.array([[RING.r_mid * math.cos(a), RING.r_mid + RING.r_mid * math.sin(a)]] * 5)
    cmd = b.tick(20)
    assert cmd.speed == 0.0


def test_exit_turn_timer_pauses_while_following_holds_the_car():
    cfg = ControllerConfig(cruise=0.5, accel=10.0, decel=10.0,
                           gap0=0.35, headway=0.8, lidar_to_front=0.2,
                           exit_turn_time=0.2, exit_steer=0.6,
                           exit_centroid_target=0.0)
    ctrl = RightOfWayController(cfg, RING)
    ctrl.m.state = EXIT
    ctrl.m.state_t = 0.0
    ctrl.m.last_t = 0.0
    ctrl.m.speed = 0.5

    arc = 0.4  # 0.2 m bumper gap: following holds the car stopped
    a = -math.pi / 2 + arc / RING.r_mid
    lead_points = np.array([[RING.r_mid * math.cos(a),
                             RING.r_mid + RING.r_mid * math.sin(a)]] * 5)
    for t in (0.1, 0.2, 0.3, 0.4):
        cmd = ctrl.step(Perception(t=t, scan_xy=lead_points, entry_exit_centroid=0.0))
        assert cmd.speed == 0.0
        assert cmd.steering == pytest.approx(cfg.exit_steer)

    cmd = ctrl.step(Perception(t=0.5, scan_xy=np.empty((0, 2)), entry_exit_centroid=0.0))
    assert cmd.steering == pytest.approx(cfg.exit_steer)
    cmd = ctrl.step(Perception(t=0.6, scan_xy=np.empty((0, 2)), entry_exit_centroid=0.0))
    assert cmd.steering == pytest.approx(cfg.exit_steer)
    cmd = ctrl.step(Perception(t=0.7, scan_xy=np.empty((0, 2)), entry_exit_centroid=0.0))
    assert cmd.steering == pytest.approx(0.0)


@pytest.mark.parametrize(("follow_during_exit", "expected_speed"), [
    (True, 0.0),
    (False, 0.5),
])
def test_exit_following_speed_limit_is_configurable(follow_during_exit, expected_speed):
    cfg = ControllerConfig(cruise=0.5, accel=10.0, decel=10.0,
                           gap0=0.35, headway=0.8, lidar_to_front=0.2,
                           exit_turn_time=1.0, follow_during_exit=follow_during_exit)
    ctrl = RightOfWayController(cfg, RING)
    ctrl.m.state = EXIT
    ctrl.m.state_t = 0.0
    ctrl.m.last_t = 0.0

    arc = 0.4  # 0.2 m bumper gap
    a = -math.pi / 2 + arc / RING.r_mid
    lead_points = np.array([[RING.r_mid * math.cos(a),
                             RING.r_mid + RING.r_mid * math.sin(a)]] * 5)
    cmd = ctrl.step(Perception(t=0.1, scan_xy=lead_points, entry_exit_centroid=0.0))

    assert cmd.lead == pytest.approx(arc - cfg.lidar_to_front, abs=0.01)
    assert cmd.speed == pytest.approx(expected_speed)


def test_exit_ends_by_distance_not_time():
    cfg = ControllerConfig()
    b = Bench(cfg)
    b.approach_to_yield()
    while b.tick().state != MERGE:
        pass
    b.yield_line = None
    while b.tick().state != FOLLOW:
        pass
    b.tick(30)
    b.exit_mark = 0.8
    b.tick()
    b.tick(100, enabled=False)                       # held still for 5 s
    assert b.ctrl.state == EXIT
    b.exit_mark = None
    for _ in range(200):
        if b.tick().state == DONE:
            break
    assert b.ctrl.state == DONE
    assert b.ctrl.m.dist - b.ctrl.m.exit_dist >= cfg.exit_run_dist


def test_hold_to_run_and_obstacle_stop():
    b = Bench()
    assert b.tick(10, enabled=False).speed == 0.0
    b.extra = np.array([[0.3, 0.0]] * 5)             # 0.10 m in front of the bumper
    cmd = b.tick(10)
    assert cmd.speed == 0.0 and cmd.stopped_by.startswith("obstacle")


def test_observe_only_never_enters():
    b = Bench(ControllerConfig(observe_only=True))
    b.approach_to_yield()
    assert b.tick(100).state == YIELD


def test_learned_model_can_only_veto():
    class Never:
        def p_safe(self, *a):
            return 0.0
    b = Bench(car_deg=300, car_speed=0.3)            # far away, slow: the rule says go
    b.ctrl.gap_model = Never()
    b.approach_to_yield()
    assert b.tick(60).state == YIELD


# ---------------------------------------------------------------- hindsight labels

def test_hindsight_labels():
    t = np.arange(0, 6, 0.1)
    phi = (math.radians(150) - (1.0 / 1.3) * t) % (2 * math.pi)
    y = hindsight_labels(t, phi, t_clear=1.8, zone=math.radians(25))
    assert y[0] == 1 and y[15] == 0 and y[-1] == -1
    assert "".join(map(str, y[:12])) == "1" * 11 + "0"


def test_gap_model_trains_and_round_trips(tmp_path):
    rng = np.random.default_rng(0)
    gap = rng.uniform(0, 8, 400)
    y = (gap > 2.5).astype(int)
    model = train(gap, np.full(400, 1.0), gap / 1.3, y, t_clear=1.8)
    assert model.p_safe(6.0, 1.0, 4.6) > 0.9 > model.p_safe(1.0, 1.0, 0.8)
    path = tmp_path / "m.json"
    model.save(str(path))
    assert GapModel.load(str(path)).p_safe(6.0, 1.0, 4.6) == pytest.approx(model.p_safe(6.0, 1.0, 4.6))
