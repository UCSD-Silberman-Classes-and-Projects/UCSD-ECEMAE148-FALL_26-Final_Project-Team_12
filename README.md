# Roundabout Right-of-Way

A RoboCar that shares a taped roundabout with a human-driven RC car.
It pulls up to the yield line, waits until the gap is long enough, enters, keeps a safe distance behind the human car whatever it does, and exits.
This is the code for MAE/ECE 148 Team 12: a ROS 2 package for the course RoboCar, a simulator that runs the same decision code, and the tools to calibrate and test it.

## How it works

The car runs five steps: APPROACH, YIELD, MERGE, FOLLOW, EXIT.
This package detects separate colored steering lines for the entry/exit road and roundabout, steers from the active line, and decides the speed.

```
camera ──> centroid_detector_node ──/roundabout/centroid/*───────┐
camera ──> tape_detector_node ──/roundabout/yield_line, exit_mark┤
LD06 LiDAR ──/scan───────────────────────────────────────────────┤
                                                                 v
                                                      right_of_way_node ──/cmd_vel──> vesc_twist_node (course)
```

**The gap rule.**
When the car stands at the yield line, the ring is always in the same place in the LiDAR's view.
So every LiDAR point can be turned into an angle around the ring centre with fixed maths.
For the nearest car, φ is the angle it still has to travel to reach our entry, and the tracker estimates its speed v from consecutive scans.

```
gap time = R · φ / v
go  ⇔  conflict zone empty  and  gap time > t_clear + margin   (3 scans in a row)
```

`t_clear` is how long your car takes from standstill at the line until it is past the conflict zone.
You measure it on the floor.

**Following.**
On the ring the speed is `min(cruise, (gap - 0.35 m) / headway)`, where gap is the bumper-to-bumper distance along the lane.
If the human car slows, the RoboCar slows; if it stops, the RoboCar stops 0.35 m behind it.

**Safety.**
A car-wide corridor in front of the bumper forces a stop at 0.15 m.
An optional hold-to-run topic stops the car within 0.5 s of being released.
A learned go / wait model can be added, but it can only veto a go, never force one.

## What is in the repo

| Path | What |
|---|---|
| `roundabout_row/core/` | The decision logic, pure Python + numpy, no ROS: ring geometry, tracker, gap rule, following, state machine, hindsight labels, tape detection |
| `roundabout_row/nodes/` | ROS 2 nodes: `right_of_way_node`, `centroid_detector_node`, `tape_detector_node`, `ring_check`, `sim_bridge_node` |
| `roundabout_row/sim/` | The scenario simulator: example track, one human-driven car, ray-cast LiDAR |
| `launch/` | `roundabout.launch.py` for the car, `sim.launch.py` for the simulator over ROS |
| `config/` | `roundabout.yaml` (your track and car), `sim.yaml` |
| `tools/train_gap_model.py` | Hindsight labels from logs at the yield line, then the go / wait classifier |
| `waymax/find_roundabouts.py` | Optional: find real roundabout scenes in Waymo's dataset |
| `test/` | 42 tests, no ROS needed |

The repository root is the ROS package, so you clone it straight into a workspace's `src/` folder.

## Try it without a car

On a laptop:

```bash
cd roundabout-right-of-way          # run everything from the repo folder
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements-dev.txt
python -m pytest test
python -m roundabout_row.sim.scenario --minutes 10 --driver random
python -m roundabout_row.sim.scenario --view
```

In the `--view` window, the up and down arrow keys change the human car's speed, Space stops it and `r` switches to a random driver.

With ROS 2, the simulated track drives the real `right_of_way_node` over topics, the same way the car will:

```bash
ros2 launch roundabout_row sim.launch.py
ros2 topic echo /roundabout/state
ros2 topic pub --once /sim/human_speed std_msgs/msg/Float32 "{data: 1.6}"
```

Every 5 seconds the sim bridge logs entries, collisions, how often the human car had to brake for the RoboCar, and whether the RoboCar got stuck in the ring.

## On the car

### 1. Build

Inside the course container (check the ROS version with `echo $ROS_DISTRO`; the code works on Foxy and Humble):

```bash
cd ~/ros2_ws/src            # your colcon workspace
git clone https://github.com/yeylucas/roundabout-right-of-way.git roundabout_row
cd ~/ros2_ws && colcon build --packages-select roundabout_row && source install/setup.bash
```

### 2. Start the course hardware nodes

Run the course's camera, LD06 LiDAR and `vesc_twist_node` as you did in the labs.
This package supplies its own dual-color centroid detector, so the course's `lane_detection_node` is not needed.
Keep `lane_guidance_node` off because it also publishes `/cmd_vel`.
This package expects `/camera/color/image_raw`, `/scan` and `/cmd_vel`.
Check them on your car with `ros2 topic list`, and change the `*_topic` parameters if yours differ.

### 3. Start this package

```bash
ros2 launch roundabout_row roundabout.launch.py
```

Edit `config/roundabout.yaml` with your measurements before launching. If the package is already built, rebuild and source the workspace so the installed config is updated. The launch file loads this config directly; no parameter file argument is needed.

## Calibrate before the first run

Do these in order. Each takes a few minutes.

1. **Track.**
   Tape the ring, an orange yield line and a blue exit mark.
   Keep the island flat (tape only), so the LiDAR sees the whole ring.
   Park the car with its front bumper at the yield line and measure the distance from the LiDAR to the ring centre: that is `ring.cx`.
   Measure the lane's inner and outer radius (`ring.r_in`, `ring.r_out`).

2. **LiDAR direction.**
   Run `ros2 run roundabout_row ring_check --ros-args --params-file your_track.yaml` with the car at the yield line.
   Put the human car on the lane straight across the ring: it should read about 180 degrees.
   On your left (where traffic comes from), it should read about 90 degrees; on your right, about 270.
   If left and right are swapped, set `lidar_clockwise: true`.
   If everything is rotated, adjust `lidar_yaw_offset_deg`.
   If the human car doesn't show up at all, the LiDAR's scan plane is above or below its body: tape a cardboard band around it at LiDAR height.

3. **Tape colours.**
   View `/roundabout/tape_mask` in rqt and adjust `yield_hsv_lo/hi` and `exit_hsv_lo/hi` until only the tape is white.
   The yield marker uses a row-coverage threshold; the exit marker uses the largest connected color component.
   Tune `exit_min_area_fraction` and `exit_roi_width` under `tape_detector_node` in `config/roundabout.yaml`
   if the exit strip is thin, diagonal, or outside the default central image region.
   Then drive up to the line by hand and watch `/roundabout/yield_line`: set `stop_row` to the value it shows when the bumper is at the line, and `slow_row` to the value about 0.5 m before.

4. **Throttle.**
   With the wheels on the floor, publish a constant throttle and time the car over 2 m with a phone:
   `ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"`.
   `throttle_per_mps` is 0.2 divided by the speed you measured.
   Raise `min_throttle` if the car doesn't move at low commands.

5. **t_clear.**
   Film 10 starts from the yield line with a phone.
   Time from standstill until the rear bumper is past the far edge of the conflict zone, take the slowest, and set it as `t_clear`.
   Keep `margin` at 0.5 s to begin with.

6. **Steering-line colors.**
   The example configuration uses green for the entry/exit steering line and magenta for the roundabout line.
   The yield marker is orange and the exit marker is blue; keep all four colors distinct.
   Tune `entry_exit_hsv_lo/hi` and `ring_hsv_lo/hi` in the `centroid_detector_node` section of `roundabout.yaml`.
   View `/roundabout/centroid_mask/entry_exit` and `/roundabout/centroid_mask/ring` in rqt to verify each mask
   selects only its intended line. The detector publishes both centroids continuously; the controller selects
   entry/exit in APPROACH, MERGE and EXIT, and the ring line in FOLLOW. If the selected line is missing while
   driving, the controller slows to a stop instead of continuing on a stale steering value. Tune `merge_dist`
   so the MERGE-to-FOLLOW switch happens where the roundabout line becomes the intended target.
   The centroid detector opens live HSV and geometry trackbars when `show_gui` is true. Press `s` in the
   centroid-view window to save the detector settings to `save_config_path` (default:
   `~/centroid_detector_tuned.yaml`); press `q` to close the GUI while leaving the node running. Reload saved
   settings with `ros2 launch roundabout_row roundabout.launch.py centroid_params:=/absolute/path/to/centroid_detector_tuned.yaml`.
   Set `show_gui: false` if the container has no display.

7. **Steering.**
   If the car steers the wrong way, set `steering_sign: -1.0`.
   Set `ring_feedforward: 0.0` to follow the line itself on the ring; only add a small steering bias after track testing.
   Tune `exit_steer` and `exit_turn_time` so the car leaves through the exit.
   The `*_centroid_target` values set the line's desired horizontal image error by stage.
   The centroid detector reports a positive error when the line appears right of image centre, so a negative target
   keeps the car to the line's right. Start with a small negative target for APPROACH, MERGE and EXIT, and `0.0`
   for FOLLOW; tune these values on your track. EXIT uses `exit_steer` during its timed turn, then follows this target.

8. **Hold-to-run (recommended).**
   Set `require_enable: true` and keep this running on a laptop on the same network while the car drives:
   `ros2 topic pub -r 10 /roundabout/enable std_msgs/msg/Bool "{data: true}"`.
   Press Ctrl-C and the car stops within half a second.

## Topics

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in | LD06 LiDAR |
| `/roundabout/centroid/entry_exit` | `std_msgs/Float32` | internal | Entry/exit line error, -1 to 1; NaN means not detected |
| `/roundabout/centroid/ring` | `std_msgs/Float32` | internal | Roundabout line error, -1 to 1; NaN means not detected |
| `/roundabout/centroid_mask/entry_exit` | `sensor_msgs/Image` | internal | Entry/exit color threshold mask for calibration |
| `/roundabout/centroid_mask/ring` | `sensor_msgs/Image` | internal | Roundabout color threshold mask for calibration |
| `/camera/color/image_raw` | `sensor_msgs/Image` | in | Camera, read by both image detectors |
| `/roundabout/yield_line` | `std_msgs/Float32` | internal | Image row of the yield line (0 top, 1 bottom), -1 if not seen |
| `/roundabout/exit_mark` | `std_msgs/Float32` | internal | Same, for the exit mark |
| `/roundabout/enable` | `std_msgs/Bool` | in | Hold-to-run, when `require_enable` is true |
| `/roundabout/restart` | `std_msgs/Empty` | in | Start a new run from APPROACH |
| `/cmd_vel` | `geometry_msgs/Twist` | out | `angular.z` steering (-1 to 1, positive = right), `linear.x` throttle |
| `/roundabout/state` | `std_msgs/String` | out | State, the GO / WAIT decision and why the car stopped |
| `/roundabout/gap_s` | `std_msgs/Float32` | out | Gap time to the next car, -1 when not at the line |
| `/roundabout/zone_busy` | `std_msgs/Bool` | out | Something in the conflict zone |
| `/roundabout/lead_m` | `std_msgs/Float32` | out | Distance to the car ahead on the ring, -1 if none |
| `/roundabout/tape_mask` | `sensor_msgs/Image` | out | Thresholded tape colours, for tuning |

Steering follows the course convention (positive = right), which is the opposite of the ROS default.

## Test it on the floor

Run each combination 5 times and record everything with `ros2 bag record -a`:
human car slow or fast, arriving well before, just as, or after the RoboCar reaches the line, and stopping on the ring.
Report collisions (must be 0), the closest distance between the cars, how often the human car had to brake for the RoboCar, and the average wait at the line.
These are the same numbers the simulator prints.

## The learned go / wait veto (optional)

1. Set `observe_only: true` and `log_csv: /root/logs/run1.csv`, park at the yield line, and let the human car drive around for 10 minutes in every way you can think of.
2. On a laptop: `python tools/train_gap_model.py logs/*.csv --t-clear 1.8 --out gap_model.json`.
   It labels every moment from what the human car did next, shows how the rule would have done, trains a logistic regression and prints unsafe goes and needless waits for several thresholds.
3. Pick a threshold, set `policy_threshold` and `gap_model_path`, and turn `observe_only` off.

The model only ever turns a GO into a WAIT.

## Waymax (optional)

`waymax/find_roundabouts.py` searches Waymo's motion dataset for real roundabouts, so you can compare your threshold with what human drivers accept.
It needs a free Waymo Open Dataset registration and runs in Colab.
The car does not need it.

## What has been verified

- The 42 tests pass on Python 3.11 (`python -m pytest test`).
- The Python simulator ran 20-minute sessions with a random human driver on all three exits: 0 collisions, 0 forced brakes, 0 stuck runs at a 0.5 s margin.
  With the rule set far too tight, it does report collisions and forced brakes, so it catches unsafe behaviour.
- The package builds with colcon on ROS 2 Humble, and `sim.launch.py` ran the real `right_of_way_node` against the simulated track over ROS topics: 9 entries in 2.5 minutes, 0 collisions.
- Not verified yet: anything on the real car.
  Topic names come from the course's 2023 packages, the LD06 angle convention depends on its driver (step 2 of the calibration checks it), and every number in `config/roundabout.yaml` is an example to replace with your own measurements.

## Limits

- The ring-coordinate trick needs the car standing at the yield line, so by default it always stops there before deciding.
  `rolling_entry: true` skips the stop, but only if you add a way to keep the LiDAR transform valid while moving.
- The simulator moves the car along a fixed path: it tests decisions and speeds, not steering.
- Merge and exit distances come from the speed the car was commanded, not from wheel odometry.
- One human car is assumed. A second circulating car is detected and respected, but the speed estimate follows only the nearest one.

## License

MIT
