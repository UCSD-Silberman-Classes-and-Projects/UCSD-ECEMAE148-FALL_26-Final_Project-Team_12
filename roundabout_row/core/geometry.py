"""Ring geometry: LiDAR points to angles around the roundabout centre.

Frames follow ROS REP-103: x forward, y left, angles counter-clockwise.
Units are metres, seconds and radians.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

TAU = 2.0 * np.pi


@dataclass(frozen=True)
class Ring:
    """The taped roundabout as the LiDAR sees it while the car is parked at the yield line.

    Measure cx and cy once with a tape measure, with the car stopped at the yield line.
    The defaults are the example track: lane 0.7 m wide, lane centre radius 1.3 m,
    yield line 1.70 m from the centre and the LiDAR 0.20 m behind the front bumper.
    """

    cx: float = 1.90                 # ring centre, metres ahead of the LiDAR
    cy: float = 0.0                  # ring centre, metres to the left of the LiDAR
    r_in: float = 0.95               # inner edge of the circulating lane
    r_out: float = 1.65              # outer edge of the circulating lane
    a_entry: float = float(np.pi)    # angle around the centre where our entry meets the lane
    zone: float = float(np.radians(25))  # half-width of the conflict zone, as an angle

    @property
    def r_mid(self) -> float:
        return 0.5 * (self.r_in + self.r_out)


def scan_to_xy(ranges, angle_min: float, angle_increment: float, yaw_offset: float = 0.0,
               clockwise: bool = False, range_min: float = 0.05, range_max: float = 12.0) -> np.ndarray:
    """LaserScan fields -> (N, 2) points in the car frame.

    yaw_offset is where the LiDAR's zero angle points, measured counter-clockwise from the
    car's forward axis. Set clockwise=True for drivers that count angles clockwise.
    """
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    if clockwise:
        a = -a
    a = a + yaw_offset
    ok = np.isfinite(r) & (r > range_min) & (r < range_max)
    return np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])])


def remaining_angles(xy: np.ndarray, ring: Ring, min_points: int = 3, split_m: float = 0.15) -> List[float]:
    """For each car-sized object in the circulating lane, the angle it still has to travel to reach us.

    Traffic circulates counter-clockwise, so an object just upstream of our entry has a small
    angle and one that has just passed it has an angle close to 2 pi.
    """
    if len(xy) == 0:
        return []
    r = np.hypot(xy[:, 0] - ring.cx, xy[:, 1] - ring.cy)
    lane = xy[(r > ring.r_in) & (r < ring.r_out)]          # drop walls, the island, people
    if len(lane) == 0:
        return []
    a = np.arctan2(lane[:, 1] - ring.cy, lane[:, 0] - ring.cx)
    phi = np.sort(np.mod(ring.a_entry - a, TAU))
    split = np.nonzero(np.diff(phi) * ring.r_out > split_m)[0] + 1  # farther apart = different objects
    return [float(c.mean()) for c in np.split(phi, split) if len(c) >= min_points]


def zone_busy(phis: List[float], ring: Ring) -> bool:
    """Something is in the conflict zone, or has just passed our entry and is still leaving it."""
    return any(p < ring.zone or p > TAU - ring.zone for p in phis)


def lead_distance(xy: np.ndarray, ring: Ring, lidar_to_front: float = 0.20,
                  max_range: float = 3.0, min_points: int = 3) -> Optional[float]:
    """Bumper-to-bumper distance along the lane to the nearest object ahead, while circulating.

    Assumes the car is on the lane centre heading counter-clockwise, so the ring centre is
    r_mid to its left. Returns None when nothing is ahead within max_range.
    """
    if len(xy) == 0:
        return None
    r_mid = ring.r_mid
    dx, dy = xy[:, 0], xy[:, 1] - r_mid
    r = np.hypot(dx, dy)
    in_lane = (r > ring.r_in) & (r < ring.r_out)
    ahead = np.mod(np.arctan2(dy, dx) + np.pi / 2, TAU) * r_mid   # arc length from the car, counter-clockwise
    arc = ahead[in_lane & (ahead > 0.05) & (ahead < max_range)]
    if len(arc) < min_points:
        return None
    arc = np.sort(arc)
    return float(arc[min_points - 1] - lidar_to_front)        # ignore single stray returns


def front_clearance(xy: np.ndarray, lidar_to_front: float = 0.20, half_width: float = 0.15,
                    look: float = 0.5) -> Optional[float]:
    """Distance from the front bumper to the nearest point in a car-wide corridor straight ahead."""
    if len(xy) == 0:
        return None
    x, y = xy[:, 0] - lidar_to_front, xy[:, 1]
    hit = (x > 0) & (x < look) & (np.abs(y) < half_width)
    return float(x[hit].min()) if np.any(hit) else None
