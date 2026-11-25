"""Optional: find real roundabout scenes in the Waymo Open Motion Dataset with Waymax.

Not needed for the car. Use it to measure what gaps real drivers accept at roundabouts.
Run in Colab or on Linux after registering at waymo.com/open:

    pip install git+https://github.com/waymo-research/waymax.git@main#egg=waymo-waymax
    gcloud auth application-default login      # in Colab: from google.colab import auth; auth.authenticate_user()
    python waymax/find_roundabouts.py --scenes 2000

WOMD has no roundabout tag, so this flags vehicles that sweep a large angle around one centre at
a near-constant radius. Check every candidate by eye: U-turns and loops also match.
"""
import argparse
import dataclasses

import numpy as np
from waymax import config as _config
from waymax import dataloader, datatypes


def circling_vehicles(s, min_sweep_deg=120, r_range=(8.0, 35.0)):
    traj = s.log_trajectory                                    # recorded motion, (objects, 91 steps)
    x, y, ok = np.asarray(traj.x), np.asarray(traj.y), np.asarray(traj.valid)
    is_car = np.asarray(s.object_metadata.object_types) == datatypes.ObjectTypeIds.VEHICLE
    hits = []
    for i in np.nonzero(is_car)[0]:
        px, py = x[i, ok[i]], y[i, ok[i]]
        if len(px) < 40:                                       # need at least 4 s of track
            continue
        a = np.column_stack([px, py, np.ones_like(px)])        # circle fit: x^2 + y^2 + D x + E y + F = 0
        d, e, f = np.linalg.lstsq(a, -(px ** 2 + py ** 2), rcond=None)[0]
        cx, cy = -d / 2, -e / 2
        r2 = cx ** 2 + cy ** 2 - f
        if r2 <= 0:
            continue
        r = np.sqrt(r2)
        resid = np.abs(np.hypot(px - cx, py - cy) - r).max()
        ang = np.unwrap(np.arctan2(py - cy, px - cx))
        if r_range[0] < r < r_range[1] and resid < 1.5 and np.degrees(abs(ang[-1] - ang[0])) > min_sweep_deg:
            hits.append((int(i), float(cx), float(cy), float(r)))
    return hits


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenes", type=int, default=2000)
    a = ap.parse_args()
    cfg = dataclasses.replace(_config.WOD_1_1_0_TRAINING, max_num_objects=64)
    found = 0
    for k, s in zip(range(a.scenes), dataloader.simulator_state_generator(config=cfg)):
        hits = circling_vehicles(s)
        if hits:
            found += 1
            print(f"scene {k}: {len(hits)} circling vehicle(s), first centre ({hits[0][1]:.0f}, {hits[0][2]:.0f}) r={hits[0][3]:.0f} m")
            # look at it: waymax.visualization.plot_simulator_state(s, use_log_traj=True)
    print(f"{found} candidate scenes out of {a.scenes}")


if __name__ == "__main__":
    main()
