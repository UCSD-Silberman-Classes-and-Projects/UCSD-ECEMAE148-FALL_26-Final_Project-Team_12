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
The car runs a readable state machine (approach, yield, merge, follow, exit) on top of camera line following and LiDAR tracking, so every decision can be explained and tested.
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
* A vision-language model gives a go / wait second opinion at the yield line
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



### Final Presentation Slides
[Final presentation slides](https://docs.google.com/presentation/d/1URaxjLUWO90O-gAEiI660783S0MUAgmaf9z5V8RaRIE/edit?usp=sharing)

### Demo Video
[Demo video](https://drive.google.com/file/d/1LVDS6gQCXM4_LQRfU-Cm18ddO51sok-X/view?usp=sharing)


## Documentation

- [Full documentation](docs/documentation.md): how the system works, running it without a car, building, calibrating and running it on the RoboCar, ROS topics, the learned go / wait veto, and what has been verified.

<hr>

## Acknowledgements

Special thank you to Professor Jack Silberman and the TAs Evan Chou and Richard Thatcher for your guidance, reliable help, hardware support, and for facilitating this course!

