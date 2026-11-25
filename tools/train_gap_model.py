"""Train the go / wait classifier from logs recorded at the yield line.

Record with the car parked at the line in observe-only mode while the human car drives around
in every way you can think of (slow, fast, sudden speed-ups, stops):

    ros2 launch roundabout_row roundabout.launch.py   # with observe_only: true and log_csv: /root/logs/run1.csv

Then, on a laptop:

    python tools/train_gap_model.py logs/*.csv --t-clear 1.8 --out gap_model.json

It prints how the hand-written rule would have done on the same moments (unsafe goes, needless
waits), trains a logistic regression, and writes gap_model.json. Put that path in
gap_model_path to use it on the car; it can only veto a go, never force one.
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from roundabout_row.core.hindsight import hindsight_labels, train  # noqa: E402


def load(paths):
    rows = []
    for path in paths:
        with open(path) as f:
            rows += [r for r in csv.DictReader(f) if r["state"] == "YIELD"]
    t = np.array([float(r["t"]) for r in rows])
    phi = np.array([float(r["phi"]) if r["phi"] else math.pi for r in rows])   # empty ring: as clear as it gets
    speed = np.array([float(r["speed"]) for r in rows])
    gap = np.array([float(r["gap_s"]) for r in rows])
    go = np.array([int(r["go"]) for r in rows])
    return t, phi, speed, gap, go


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("csv", nargs="+")
    ap.add_argument("--t-clear", type=float, required=True, help="the t_clear you measured, seconds")
    ap.add_argument("--zone-deg", type=float, default=25.0)
    ap.add_argument("--out", default="gap_model.json")
    a = ap.parse_args()

    t, phi, speed, gap, go = load(a.csv)
    if len(t) == 0:
        sys.exit("no YIELD rows in the logs")
    # label each continuous stretch of logging on its own
    breaks = np.nonzero(np.diff(t) > 0.5)[0] + 1
    y = np.concatenate([hindsight_labels(tt, pp, a.t_clear, math.radians(a.zone_deg))
                        for tt, pp in zip(np.split(t, breaks), np.split(phi, breaks))])
    known = y >= 0
    print(f"{len(t)} scans, {known.sum()} labelled, {int((y[known] == 1).sum())} safe moments")
    unsafe_goes = int(((go == 1) & (y == 0)).sum())
    needless_waits = int(((go == 0) & (y == 1)).sum())
    print(f"rule on the same moments: {unsafe_goes} unsafe goes, {needless_waits} needless waits")

    model = train(gap, speed, phi, y, a.t_clear)
    if model is None:
        sys.exit("not enough labelled data with both outcomes yet: record longer and vary the human car more")
    p = np.array([model.p_safe(g, s, f) for g, s, f in zip(gap, speed, phi)])
    print("rule + model as a veto, by threshold (set the one you pick as policy_threshold):")
    for th in (0.5, 0.6, 0.7, 0.8, 0.9):
        veto_go = (go == 1) & (p >= th)
        print(f"  P >= {th:.1f}: {int((veto_go & (y == 0)).sum())} unsafe goes, "
              f"{int((~veto_go & (y == 1)).sum())} needless waits")
    model.save(a.out)
    print(f"wrote {a.out}")


if __name__ == "__main__":
    main()
