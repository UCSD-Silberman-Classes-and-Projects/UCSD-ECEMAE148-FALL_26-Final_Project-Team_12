"""Follows the nearest circulating car across LiDAR scans and estimates its speed."""
from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional

import numpy as np

from .geometry import TAU, Ring, zone_busy


@dataclass
class Estimate:
    """What the right-of-way logic knows about the ring after one scan."""

    t: float                      # time of the scan, s
    scans: int                    # scans since the tracker was reset
    phi: Optional[float]          # nearest car's remaining angle, rad; None when the ring is empty
    omega: float                  # its angular speed toward us, rad/s
    zone_busy: bool
    track_scans: int              # scans the current car has been followed for
    ready: bool                   # enough scans to trust the speed estimate

    def speed(self, ring: Ring) -> float:
        return self.omega * ring.r_mid

    def gap_s(self, ring: Ring, stopped_speed: float = 0.05) -> float:
        """Time until the nearest car reaches our entry; inf if the ring is empty or the car is stopped."""
        if self.phi is None or self.speed(ring) < stopped_speed:
            return float("inf")
        return self.phi / self.omega


class RingTracker:
    """Exponential smoothing of the nearest car's angular speed, safe across the 0 / 2 pi wrap.

    A jump faster than any RC car can drive starts a new track, so a stray cluster can't
    produce a confident speed.
    """

    def __init__(self, ring: Ring, alpha: float = 0.3, warmup: int = 5, omega_max: float = 3.0):
        self.ring = ring
        self.alpha = alpha
        self.warmup = warmup
        self.omega_max = omega_max
        self.reset()

    def reset(self) -> None:
        self.scans = 0
        self.track_scans = 0
        self.prev_t: Optional[float] = None
        self.prev_phi: Optional[float] = None
        self.omega = 0.0

    def update(self, t: float, phis: List[float]) -> Estimate:
        self.scans += 1
        phi = min(phis) if phis else None
        if phi is None:
            self.track_scans = 0
            self.prev_phi = None
            self.omega = 0.0
        elif self.prev_phi is None or self.prev_t is None or t <= self.prev_t:
            self.track_scans = 1
            self.omega = 0.0
        else:
            d = self.prev_phi - phi
            if d < -np.pi:
                d += TAU                 # the car passed our entry: 0 -> 2 pi
            elif d > np.pi:
                d -= TAU
            w = d / (t - self.prev_t)
            if abs(w) > self.omega_max:
                self.track_scans = 1     # a different object: start over
                self.omega = 0.0
            else:
                self.track_scans += 1
                self.omega += self.alpha * (w - self.omega)
        self.prev_t, self.prev_phi = t, phi
        ready = self.scans >= self.warmup and (phi is None or self.track_scans >= self.warmup)
        return Estimate(t=t, scans=self.scans, phi=phi, omega=self.omega,
                        zone_busy=zone_busy(phis, self.ring), track_scans=self.track_scans, ready=ready)


def should_go(est: Estimate, ring: Ring, t_clear: float, margin: float, stopped_speed: float = 0.05) -> bool:
    """The gap rule: go only if the conflict zone is empty and the next car is far enough away in time."""
    if not est.ready or est.zone_busy:
        return False
    if est.phi is None:
        return True                                   # ring is empty
    if est.speed(ring) < stopped_speed:
        return est.phi > np.pi / 2                    # a stopped car closer than a quarter lap blocks us
    return est.phi / est.omega > t_clear + margin
