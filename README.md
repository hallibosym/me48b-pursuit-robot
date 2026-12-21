# Multi-Sensor Person Tracking and Pursuit Robot with Building-Wide Camera Assistance

Repository: https://github.com/hallibosym/me48b-pursuit-robot

ME 48B – Introduction to Mobile Robotics, Bogazici University — term project (team of 3).

A simulated TurtleBot3 Waffle patrols an office building, detects a moving person with its
**RGB-D camera, 2D LiDAR and thermal camera**, fuses the detections in a **multi-sensor EKF**,
follows the person with **Nav2**, re-acquires them with the help of **fixed building security
cameras** when contact is lost, and finally aims a **pan-tilt water gun** and "sprays" a harmless
marker whose hit is decided by **ray casting**.

![node graph](docs/figures/node_graph_tb.png)

## Contents

| package | what it contains |
|---|---|
| `pursuit_description` | `config/building.yaml` (single source of truth: walls, doors, rooms, furniture, security cameras, person waypoint graph), world generator `scripts/gen_world.py`, generated worlds (`office.sdf`, `office_dark.sdf`), robot model `models/pursuit_bot.sdf` + `urdf/pursuit_bot.urdf`, SLAM map `maps/office.{pgm,yaml}` |
| `pursuit_bringup` | `demo.launch.py` (whole system, one command), `sim.launch.py`, `mapping.launch.py`, Nav2 / robot_localization / slam_toolbox / bridge configs, RViz config |
| `pursuit_msgs` | `Detection`, `SecurityReport`, `ShotResult` |
| `pursuit_perception` | `camera_detector` (HSV + depth), `lidar_detector` (clusters not on the static map), `thermal_detector` (heat segmentation, bearing + coarse range), `target_ekf` (constant-velocity EKF, range/bearing + bearing-only updates, gating, track management), `security_monitor` (fixed cameras → room + floor position) |
| `pursuit_behavior` | `pursuit_manager` (state machine + Nav2 actions + spray logic), `turret_controller` (pan/tilt aiming with flight-time lead), `person_mover` (simulated person, ground truth), `shot_referee` (ray-cast hit check against ground truth) |
| `pursuit_eval` | `run_logger` (per-run CSV/JSONL), `mapping_tour`, `scripts/run_trials.py` (batch experiments), `scripts/analyze.py` (KPIs, tables, plots), `scripts/node_graph.py` |
| `docs/` | report (Markdown → PDF), slides, figures |
| `results/` | KPI tables (`kpi_tables.md`), `summary.json`, plots |

## Requirements

Tested on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8)**, NVIDIA GPU (the sensors are
rendered: GPU LiDAR, RGB-D, thermal, 4 security cameras).

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-turtlebot3-description \
  ros-jazzy-ros-gz ros-jazzy-cv-bridge python3-opencv python3-matplotlib python3-yaml
```

## Build

```bash
cd <this repo>
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
# everything, with Gazebo GUI and RViz
ros2 launch pursuit_bringup demo.launch.py gui:=true rviz:=true

# headless (what the experiments use)
ros2 launch pursuit_bringup demo.launch.py
```

Useful launch arguments (all `true/false` unless noted):

| argument | default | meaning |
|---|---|---|
| `use_camera`, `use_lidar`, `use_thermal` | true | which sensors the **driving** EKF fuses (closed-loop ablation) |
| `shadow_ekfs` | true | also run camera-only / LiDAR-only / thermal-only EKFs on the same data (offline ablation) |
| `use_security` | true | use the building security cameras for re-acquisition |
| `fire` | true | allow the water gun to spray (mission ends on the first hit) |
| `lowlight` | false | dark building (`office_dark.sdf`): RGB colour detection fails, thermal still works |
| `person_mode` | random | `random` (seeded random walk on the waypoint graph), `scripted`, `static` |
| `person_start`, `seed` | – / 1 | start node of the person / random seed |
| `log_dir`, `duration` | – / 300 | write KPI logs to this folder for `duration` s |
| `manager` | true | `false` keeps the robot still (sensor tests) |

Watch the mission while it runs (second terminal; events are kept, so it also works when started late):

```bash
ros2 run pursuit_eval watch_events      # states, security reports, spray, hit result, mission end (readable)
ros2 topic echo /pursuit/state
```

With `fire:=true` (default) the person starts hidden in room NE, the mission ends at the first hit and
the robot stops (state `DONE`). `person_start:=sw_3` hides it in the room without a security camera;
`fire:=false` gives continuous following (person starts in front of the robot).

## Rebuilding the map (done once, map is in the repo)

```bash
ros2 launch pursuit_bringup mapping.launch.py map_out:=$PWD/src/pursuit_description/maps/office
```
slam_toolbox maps while Nav2 drives a scripted tour through every room; the saved map is shifted so
that the `map` frame coincides with the Gazebo world frame. If you change `building.yaml`, regenerate
the worlds first: `python3 src/pursuit_description/scripts/gen_world.py`.

## Experiments and KPIs

```bash
# 5 runs of each experiment, 3 simulations in parallel (isolated by ROS_DOMAIN_ID / GZ_PARTITION)
python3 src/pursuit_eval/scripts/run_trials.py --exp tracking nocams mission mission_nocams lowlight --runs 5 --parallel 3
python3 src/pursuit_eval/scripts/analyze.py          # -> results/kpi_tables.md, results/plots/*.png
```

| experiment | setup |
|---|---|
| `tracking` | follow only (no spraying), random walk with sprints, all sensors, security cameras on |
| `nocams` | same seeds, security cameras off (re-acquisition baseline) |
| `mission` | person starts hidden in a room; find, follow and tag it (timeout 300 s) |
| `mission_nocams` | same, without security cameras |
| `lowlight` | dark building, follow only |

KPIs: tracking RMSE / coverage of the fused vs single-sensor EKFs, re-acquisition success rate and
time with vs without security cameras, mission success rate and time-to-hit. Results:
[`results/kpi_tables.md`](results/kpi_tables.md).

## Results (5 seeded runs per condition, full tables in [`results/kpi_tables.md`](results/kpi_tables.md))

| KPI | result |
|---|---|
| Tracking RMSE / median, fused EKF | **0.25 m / 0.10 m**, valid track 67 % of the time |
| same, camera-only / LiDAR-only / thermal-only | 0.21 / 1.36 / 0.25 m RMSE, track 61 / 64 / 61 % of the time |
| Low light (camera blind), fused | 0.22 m RMSE, track 66 % of the time |
| Re-acquisition with / without security cameras | **100 %** / 94 % of losses (long losses: 100 % / 89 %) |
| Mission success, with / without cameras | 5/5 / 5/5, time-to-hit **22.6 ± 11.1 s** / 37.5 ± 18.7 s |
| Sprays | 10 of 11 hit (1.0–2.9 m) |
| Security cameras | correct room in 98.6 % of reports, median floor error 0.14 m |

Report: [`docs/report/report.pdf`](docs/report/report.pdf) (source `report.md`). Slides:
[`docs/slides/slides.pptx`](docs/slides/slides.pptx) (generated by `make_slides.py`). Demo video:
[`docs/media/demo.mp4`](docs/media/demo.mp4), recorded with `docs/media/record_demo.sh`.

```bash
# rebuild the report and the slides after new experiments
cd docs/report && pandoc report.md -o report.pdf --pdf-engine=xelatex -V mainfont="DejaVu Serif" -V monofont="DejaVu Sans Mono"
python3 -m venv --system-site-packages /tmp/pptx && /tmp/pptx/bin/pip install python-pptx
/tmp/pptx/bin/python docs/slides/make_slides.py
```

## Performance notes

* Headless runs start `gz sim -s --headless-rendering` so the sensors are rendered on the GPU (EGL);
  without the flag Gazebo silently fell back to CPU rendering and three parallel runs overloaded a
  16-core machine.
* Gazebo publishes `/clock` every 2 ms physics step. `pursuit_bringup/clock_throttle` (C++) republishes
  it at 100 Hz; at 500 Hz every Python node spent ~30 % of a core on clock callbacks alone.
* Under load, detections are only fused if the robot pose at the sensor stamp is known (no
  extrapolation beyond 0.12 s), and the RGB image is paired with the depth image of the same stamp.

## Deviations from the proposal (honest list)

* **ROS 2 Jazzy + Gazebo Harmonic** instead of Humble + Ignition Fortress: this is what the
  development machine runs (Ubuntu 24.04); the code is plain rclpy and would port back easily.
* **TurtleBot3 Waffle** (from `nav2_minimal_tb3_sim`) instead of TurtleBot4; we derived our own SDF
  from it: RGB-D camera instead of depth-only, added thermal camera, 10 Hz LiDAR, pan-tilt water gun,
  ground-truth odometry, and a fix for the stock model's detached IMU link (IMU read zero).
* **Person = coloured cylinder** moved kinematically along a waypoint graph (with random sprints),
  not an animated Gazebo actor: actors are not reliably seen by the GPU LiDAR / thermal sensor.
* **Colour-based person detection** (HSV segmentation of a magenta suit) instead of YOLO: no deep
  learning stack on the machine and no time to train/validate; YOLO is future work. The thermal
  camera covers the "appearance-independent" detector role.
* **Spray only between 0.6 and 3 m**: the simulated person has no collision and could walk into the
  robot; two early "hits" at 0.2 m (nozzle inside the body) were removed by this rule.
* **The water gun is simulated, the spray is not a physical water jet**: the referee node ray-casts the
  spray from the *actual* water gun joint angles against the ground-truth person (body cylinder,
  advanced by the flight time) and the static walls of the map.
* Robot pose for sensor data is interpolated from `/odometry/filtered` + AMCL's `map→odom`
  instead of Python TF lookups at sensor stamps (those returned stale transforms → >10° errors
  while turning; see report §4).
* **Person sprints** (1.0 m/s, faster than the robot's 0.45 m/s) were added to the person model:
  without them the robot never lost the person and re-acquisition could not be measured.

## Team

* **Halil İbrahim Sayım** – perception and target fusion (detectors, EKF, sensor ablation); report and slides, alignment with the proposal, Git repository; presents Part 2 (perception & fusion).
* **Ömer Kayra Bekar** – simulation world, robot model and ROS 2 system architecture (Nav2/AMCL, launch), implementation and evaluation runs; presents Part 1 (problem & system).
* **Mustafa Enes Kuday** – behaviour and results analysis (state machine, security-camera re-acquisition, mission KPIs, demo); presents Part 3 (behaviour, results & demo).
