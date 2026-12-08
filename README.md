# <div align="center">Roundabout Right-of-Way Negotiation</div>
### <div align="center">ECE/MAE 148 Final Project</div>
#### <div align="center">Team 12 Fall 2026</div>

<div align="center"><img src="docs/media/car.webp" alt="Our RoboCar on the taped roundabout" width="600"></div>

## Team Members

Ethan Modigh - MAE

Ryan Teck - MAE

Gabriel Guan - MAE

Richard Kim - ECE

Lucas Yeykelis - DSC

<hr>

## Abstract

Our RoboCar shares a taped single-lane roundabout with a human-driven RC car and negotiates right-of-way on its own.
It follows the entry road, stops at the yield line, and uses its LiDAR to measure how far away the circulating car is and how fast it is coming.
It enters only when the gap gives it enough time to merge safely, then follows the human car at a safe distance that adapts to whatever that car does, and leaves at the exit.
Instead of an end-to-end neural network, the car runs a readable state machine (approach, yield, merge, follow, exit) on top of camera line following and LiDAR tracking, so every decision can be explained and tested.
The same decision code runs on the car, in a Python simulator and in a ROS 2 simulation bridge.

<hr>

## What We Promised
### Must Have
* Taped roundabout with one entrance and one exit
* Autonomous lane following around the circle
* Stops at the yield line when traffic is coming
* Merges only into safe gaps, zero collisions
* Follows at a safe distance, then exits

### Nice to Have
* Generative AI in the control loop: a vision-language model gives a go / wait second opinion at the yield line
* Simulate the roundabout with other agents first, then transfer to the real car
* Handle a car merging at the same time
* Second entrance or exit

<hr>

## Accomplishments

- Built a ROS 2 package (`roundabout_row`) that runs the whole roundabout behaviour on the course RoboCar: two camera detectors, LiDAR tracking and a right-of-way controller that drives the VESC through `/cmd_vel`
- Gap acceptance from LiDAR: at the yield line every LiDAR point is converted to an angle around the ring centre, the circulating car is tracked across scans, and the car enters only when the time gap exceeds its measured clear time plus a margin
- Adaptive following on the ring: speed = `min(cruise, (gap - 0.35 m) / headway)`, so the RoboCar slows and stops behind the human car
- Dual-colour line following: separate entry/exit and roundabout steering lines with independent PID gains, plus colour-tape detection of the yield line and the exit mark
- Live tuning GUIs for every camera threshold and region, saving straight into `config/roundabout.yaml`
- Our own hardware launch with automatic USB port detection for the LD06 LiDAR and the VESC
- A simulator of our exact scenario (one human-driven car, ray-cast LiDAR) that runs the same controller code, which covers our "simulate first" nice-to-have, and a ROS 2 bridge that runs the real node with no car
- 74 automated tests that run without ROS

<hr>

## Challenges

- The stock pyvesc library crashed on our VESC's firmware (6.5) while reading the firmware version, so we wrote our own VESC node with a safe version read
- Camera topic names on the course Oak-D setup differed from older course code (`/camera/color/image_0`)
- Colour thresholds for four different tapes changed with lighting, which led us to build the tuning GUIs
- Our sparse LiDAR returns sometimes missed the car ahead, so lead detection needed a lower point threshold (`lead_min_points`)
- Getting the merge and exit turns reliable took several rounds of tuning: forced merge steering, a motion-based exit timer and separate PID gains for the entry road and the ring
- The LiDAR's ring-coordinate trick only holds while the car stands at the yield line, so the car always stops at the line before deciding

<hr>

## Final Project Videos

*Click the thumbnails to open the media.*

### Final Presentation Slides
[Final presentation slides](LINK_TO_SLIDES)

### Demo Video
[Demo video](LINK_TO_DEMO_VIDEO)

<hr>

## Documentation

The repository root is a ROS 2 package: clone it into a colcon workspace's `src/` folder.
The sections below explain how the system works, how to run it without a car, and how to build, calibrate and run it on the RoboCar.

### How it works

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
Lead detection requires three LiDAR returns in the ring lane by default. Set `lead_min_points` in
`config/roundabout.yaml` to `2` or `1` for a sparser LiDAR scan; lower values are more sensitive to stray returns.

**Safety.**
A car-wide corridor in front of the bumper forces a stop at 0.15 m.
An optional hold-to-run topic stops the car within 0.5 s of being released.
A learned go / wait model can be added, but it can only veto a go, never force one.

### What is in the repo

| Path | What |
|---|---|
| `roundabout_row/core/` | The decision logic, pure Python + numpy, no ROS: ring geometry, tracker, gap rule, following, state machine, hindsight labels, tape detection |
| `roundabout_row/nodes/` | ROS 2 nodes: `right_of_way_node`, camera detectors, `hardware_vesc_twist_node`, `ring_check`, `sim_bridge_node` |
| `roundabout_row/sim/` | The scenario simulator: example track, one human-driven car, ray-cast LiDAR |
| `launch/` | `hardware.launch.py` for the car's drivers, `roundabout.launch.py` for the app, `sim.launch.py` for the simulator |
| `config/` | `roundabout.yaml` (your track and car), `sim.yaml` |
| `tools/train_gap_model.py` | Hindsight labels from logs at the yield line, then the go / wait classifier |
| `waymax/find_roundabouts.py` | Optional: find real roundabout scenes in Waymo's dataset |
| `test/` | 74 tests, no ROS needed |

The repository root is the ROS package, so you clone it straight into a workspace's `src/` folder.

### Try it without a car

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

### On the car

#### 1. Build

Inside the course container (check the ROS version with `echo $ROS_DISTRO`; the code works on Foxy and Humble):

```bash
cd ~/ros2_ws/src            # your colcon workspace
git clone https://github.com/yeylucas/roundabout-right-of-way.git roundabout_row
cd ~/ros2_ws && colcon build --packages-select roundabout_row && source install/setup.bash
```

#### 2. Start the hardware, then the application

In one terminal, start the drivers:

```bash
ros2 launch roundabout_row hardware.launch.py
```

In a second terminal, start the detectors and controller:

```bash
cd ~/ros2_ws/src/roundabout_row
ros2 launch roundabout_row roundabout.launch.py
```

`hardware.launch.py` launches only the UCSD Oak-D camera (`multi_cam/cams`), LD06 LiDAR (`ldlidar`) and a
VESC driver. It detects the USB serial device paths at startup; the LD06 normally appears
as `/dev/ttyUSB*` and the VESC as `/dev/ttyACM*`. Detection stops with an error instead of choosing arbitrarily
if multiple devices match. To select a port explicitly:

```bash
ros2 launch roundabout_row hardware.launch.py lidar_port:=/dev/serial/by-id/usb-... vesc_port:=/dev/serial/by-id/usb-...
```

The launch expects the course container's Oak-D `multi_cam` package, LD06 `ldlidar` driver and the course
`ucsd_robocar_lane_detection2_pkg` calibration file to be installed, with the devices visible inside the
container. It reuses the course VESC calibration values while opening the detected USB device. This package
supplies its own dual-color centroid detector,
so the course's `lane_detection_node` is not needed. Keep `lane_guidance_node` off because it also publishes
`/cmd_vel`. The default image topic is `/camera/color/image_0`; change each detector's `camera_topic` parameter
in `config/roundabout.yaml` if your camera publishes elsewhere.

`roundabout.launch.py` loads and updates `config/roundabout.yaml` in the source checkout when launched from the
package source root, as described below. Do not run `hardware.launch.py` alongside the course's
`hardware_only.launch.py`; both open the camera and the VESC.

### Calibrate before the first run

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
   Start the camera and run `ros2 launch roundabout_row vision_tuning.launch.py` from the package source root.
   This opens the tape and centroid detector GUIs without starting the right-of-way controller. Set
   `show_gui: true` under each detector in `config/roundabout.yaml` if the windows are disabled. The tape GUI
   has separate Yield tape HSV and Exit tape HSV windows, plus Tape detection geometry, Tape masks and Tape
   detector view. Tune the HSV sliders until the intended tape is white in the side-by-side masks; the view
   shows each search region and the detected bottom row. Press `s` in a tape window to save its values directly
   to `config/roundabout.yaml`, or `q` to close its windows while leaving that detector running. The standard
   `roundabout.launch.py` uses saved values automatically. A graphical display is required.
   The yield marker uses a row-coverage threshold; the exit marker uses the largest connected color component.
   Tune `exit_min_area_fraction` and `exit_roi_width` under `tape_detector_node` in `config/roundabout.yaml`
   if the exit strip is thin, diagonal, or outside the default central image region.
   Then approach the line slowly while watching `/roundabout/yield_line`. Set `slow_row` to the observed value about 0.5 m before the line, and `stop_row` to a value near the bottom of the image that the detector reports before the line disappears. At that point the car creeps until the line leaves view, then stops. Set `yield_line_extra_creep_s` to `0.0` to stop immediately on disappearance; increase it gradually if the car still stops too far back. Calibrate on the floor at low speed, since the extra time depends on actual speed and braking response.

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
   To open the centroid GUI:
   1. Start the camera driver and confirm `/camera/color/image_0` is publishing.
   2. From the package source root, run:
      ```bash
      cd ~/ros2_ws/src/roundabout_row
      ros2 launch roundabout_row vision_tuning.launch.py
      ```
      This opens both detector GUIs without starting the right-of-way controller. It requires a graphical
      display; `centroid_detector_node.show_gui` in `config/roundabout.yaml` must be `true`.
   3. In **Entry/exit HSV** and **Roundabout HSV**, adjust the H/S/V sliders until each mask selects only its
      intended steering line. Use **Centroid masks** to compare the two masks. In **Centroid view**, check that
      the crop and detected centroids follow the line you intend the car to track.
   4. Use **Centroid geometry** to tune camera center, crop width, vertical ROI, and minimum pixel/row counts.
      Press `s` in a centroid window to save these values into the `centroid_detector_node` section of
      `config/roundabout.yaml`. Press `q` to close the centroid windows; the node keeps running. No separate
      tuning file or parameter-path argument is needed.

   The standard `roundabout.launch.py` reads the saved settings on its next start. The detector publishes both
   centroids continuously; the controller selects entry/exit in APPROACH and EXIT, and the ring line in MERGE
   and FOLLOW. If the selected line is missing while driving, the controller slows to a stop instead of continuing
   on a stale steering value. Tune `merge_dist` so the MERGE-to-FOLLOW switch happens where the roundabout line
   becomes the intended target.

7. **Steering.**
   If the car steers the wrong way, set `steering_sign: -1.0`.
   Set `approach_centroid_steering: false` to keep steering straight in APPROACH; set it to `true` to follow the
   entry/exit centroid while approaching. The setting does not affect MERGE, YIELD or EXIT.
   Set `ring_feedforward: 0.0` to follow the line itself on the ring; only add a small steering bias after track testing.
   Tune `exit_steer` and `exit_turn_time` so the car leaves through the exit. The exit-turn timer
   counts commanded-motion time and pauses while the controller commands a stop.
   `follow_during_exit: false` disables the lead-gap speed limit during that timed turn; the
   front-obstacle stop and other safety checks remain active.
   The entry/exit line and roundabout line have independent PID gains: tune `entry_exit_kp`, `entry_exit_ki`,
   and `entry_exit_kd` for APPROACH, YIELD and EXIT line following, and `ring_kp`, `ring_ki`, and `ring_kd`
   for MERGE and FOLLOW. Both integral gains default to `0.0`; start with P/D and increase I only if persistent
   steering error remains.
   The `*_centroid_target` values set the line's desired horizontal image error by stage.
   The centroid detector reports a positive error when the line appears right of image centre, so a negative target
   keeps the car to the line's right. Start with a small negative target for APPROACH, MERGE and EXIT, and `0.0`
   for FOLLOW; tune these values on your track. EXIT uses `exit_steer` during its timed turn, then follows this target.

8. **Hold-to-run (recommended).**
   Set `require_enable: true` and keep this running on a laptop on the same network while the car drives:
   `ros2 topic pub -r 10 /roundabout/enable std_msgs/msg/Bool "{data: true}"`.
   Press Ctrl-C and the car stops within half a second.

### Topics

| Topic | Type | Direction | Meaning |
|---|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | in | LD06 LiDAR |
| `/roundabout/centroid/entry_exit` | `std_msgs/Float32` | internal | Entry/exit line error, -1 to 1; NaN means not detected |
| `/roundabout/centroid/ring` | `std_msgs/Float32` | internal | Roundabout line error, -1 to 1; NaN means not detected |
| `/roundabout/centroid_mask/entry_exit` | `sensor_msgs/Image` | internal | Entry/exit color threshold mask for calibration |
| `/roundabout/centroid_mask/ring` | `sensor_msgs/Image` | internal | Roundabout color threshold mask for calibration |
| `/camera/color/image_0` | `sensor_msgs/Image` | in | Camera, read by both image detectors |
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

### Test it on the floor

Run each combination 5 times and record everything with `ros2 bag record -a`:
human car slow or fast, arriving well before, just as, or after the RoboCar reaches the line, and stopping on the ring.
Report collisions (must be 0), the closest distance between the cars, how often the human car had to brake for the RoboCar, and the average wait at the line.
These are the same numbers the simulator prints.

### The learned go / wait veto (optional)

1. Set `observe_only: true` and `log_csv: /root/logs/run1.csv`, park at the yield line, and let the human car drive around for 10 minutes in every way you can think of.
2. On a laptop: `python tools/train_gap_model.py logs/*.csv --t-clear 1.8 --out gap_model.json`.
   It labels every moment from what the human car did next, shows how the rule would have done, trains a logistic regression and prints unsafe goes and needless waits for several thresholds.
3. Pick a threshold, set `policy_threshold` and `gap_model_path`, and turn `observe_only` off.

The model only ever turns a GO into a WAIT.

### Waymax (optional)

`waymax/find_roundabouts.py` searches Waymo's motion dataset for real roundabouts, so you can compare your threshold with what human drivers accept.
It needs a free Waymo Open Dataset registration and runs in Colab.
The car does not need it.

### What has been verified

- All 74 offline tests pass (`python -m pytest test`).
- The Python simulator ran 20-minute sessions with a random human driver on all three exits: 0 collisions, 0 forced brakes and 0 stuck runs at a 0.5 s margin.
  With the gap rule set far too tight it reports collisions and forced brakes, so it catches unsafe behaviour.
- The package builds with colcon on ROS 2 Humble, and `sim.launch.py` ran the real `right_of_way_node` against the simulated track over ROS topics.
- On the RoboCar, `config/roundabout.yaml` holds the values we tuned on our track: camera topic, tape and line colours, PID gains, headway and exit steering.
  On a different track or car, repeat the calibration above.

### Limits

- The ring-coordinate trick needs the car standing at the yield line, so by default it always stops there before deciding.
  `rolling_entry: true` skips the stop, but only if you add a way to keep the LiDAR transform valid while moving.
- The simulator moves the car along a fixed path: it tests decisions and speeds, not steering.
- Merge and exit distances come from the speed the car was commanded, not from wheel odometry.
- One human car is assumed. A second circulating car is detected and respected, but the speed estimate follows only the nearest one.

## Acknowledgements

Special thank you to Professor Silberman and the TAs for facilitating this course!

README.md format, reference to [148sp26-spring-2026-final-project-team-4](https://github.com/UCSD-Silberman-Classes-and-Projects/148sp26-spring-2026-final-project-team-4)

<hr>

## Contacts

* Ethan Modigh
* Ryan Teck
* Gabriel Guan
* Richard Kim
* Lucas Yeykelis

<hr>

## License

MIT
