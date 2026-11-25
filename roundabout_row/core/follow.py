"""Speed for keeping a safe distance behind the car ahead on the ring."""
from __future__ import annotations

from typing import Optional


def follow_speed(lead: Optional[float], cruise: float, gap0: float = 0.35, headway: float = 0.8) -> float:
    """min(cruise, (gap - gap0) / headway), never negative.

    lead is the bumper-to-bumper distance along the lane (None when nothing is ahead).
    If the car ahead slows, the gap shrinks and so does our speed; if it stops, we stop gap0 behind it.
    """
    if lead is None:
        return cruise
    return max(0.0, min(cruise, (lead - gap0) / headway))
