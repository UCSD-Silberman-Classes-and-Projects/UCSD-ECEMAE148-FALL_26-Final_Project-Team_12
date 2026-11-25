"""Hindsight labels and the go / wait classifier trained from them.

Log the tracker while the car waits at the yield line (observe_only mode), then ask for each
moment: had we gone right then, would the human car have stayed out of the conflict zone until
we were clear? The answer is the label, computed from what the car actually did next.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

from .geometry import TAU

GAP_CAP = 10.0   # gap ratios above this mean "nothing coming"; keeps the features finite


def hindsight_labels(t: Sequence[float], phi: Sequence[float], t_clear: float, zone: float) -> np.ndarray:
    """1 = going at this moment would have been safe, 0 = unsafe, -1 = the log ends too soon to tell.

    t and phi are the scan times and the human car's remaining angle, from one continuous wait.
    Rows where the car is already in the zone are labelled 0.
    """
    t = np.asarray(t, dtype=float)
    phi = np.asarray(phi, dtype=float)
    y = np.full(len(t), -1, dtype=int)
    for i in range(len(t)):
        if t[-1] < t[i] + t_clear:
            break
        window = (t >= t[i]) & (t <= t[i] + t_clear)
        clear = (phi[window] > zone) & (phi[window] < TAU - zone)
        y[i] = int(np.all(clear))
    return y


def features(gap_s: np.ndarray, speed: np.ndarray, phi: np.ndarray, t_clear: float) -> np.ndarray:
    """(gap ratio, car speed m/s, remaining angle rad), the same three numbers in sim and on the car."""
    ratio = np.minimum(np.asarray(gap_s, dtype=float) / t_clear, GAP_CAP)
    return np.column_stack([ratio, np.asarray(speed, dtype=float), np.asarray(phi, dtype=float)])


@dataclass
class GapModel:
    """Logistic regression stored as plain numbers, so the car needs only numpy to run it."""

    weights: np.ndarray
    bias: float
    t_clear: float

    def p_safe(self, gap_s: float, speed: float, phi: float) -> float:
        x = features(np.array([gap_s]), np.array([speed]), np.array([phi]), self.t_clear)[0]
        return float(1.0 / (1.0 + np.exp(-(x @ self.weights + self.bias))))

    def save(self, path: str) -> None:
        with open(path, "w") as f:
            json.dump({"weights": self.weights.tolist(), "bias": self.bias, "t_clear": self.t_clear}, f, indent=2)

    @classmethod
    def load(cls, path: str) -> "GapModel":
        with open(path) as f:
            d = json.load(f)
        return cls(np.asarray(d["weights"], dtype=float), float(d["bias"]), float(d["t_clear"]))


def train(gap_s, speed, phi, y, t_clear: float) -> Optional[GapModel]:
    """Fit on rows with a known label. Needs scikit-learn (laptop only, not the car)."""
    from sklearn.linear_model import LogisticRegression

    y = np.asarray(y)
    keep = y >= 0
    if keep.sum() < 20 or len(set(y[keep].tolist())) < 2:
        return None
    x = features(gap_s, speed, phi, t_clear)[keep]
    clf = LogisticRegression(max_iter=1000).fit(x, y[keep])
    return GapModel(weights=clf.coef_[0].astype(float), bias=float(clf.intercept_[0]), t_clear=t_clear)
