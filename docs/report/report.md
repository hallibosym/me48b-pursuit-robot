---
title: "Multi-Sensor Person Tracking and Pursuit Robot with Building-Wide Camera Assistance"
subtitle: "ME 48B – Introduction to Mobile Robotics, Term Project Report"
author: "Halil İbrahim Sayım, Ömer Kayra Bekar, Mustafa Enes Kuday — Bogazici University"
date: "21 December 2026"
geometry: margin=2cm
fontsize: 10pt
papersize: a4
colorlinks: true
header-includes:
  - \usepackage{float}
  - \floatplacement{figure}{H}
  - \usepackage{booktabs}
  - \setlength{\parskip}{3pt}
---

# 1. Problem and KPIs

A mobile robot patrols the corridors of an indoor office building and must **detect, track and
follow a moving person**, **re-locate the person after losing sight** of them (e.g. when they turn
a corner or enter a room) using the building's **fixed security cameras**, and finally **tag** the
person with a simulated water gun on a pan-tilt mount. The whole system runs in
simulation (Gazebo Harmonic + ROS 2 Jazzy). Inputs are a pre-built static map, the robot's sensor
streams (2D LiDAR, RGB-D camera, thermal camera, wheel odometry, IMU) and the security-camera feeds.

We committed to the following **key performance indicators**, all measured against simulator
ground truth that is published *only* for evaluation:

| KPI | definition |
|---|---|
| Tracking error | RMSE (and median / 95th percentile) of the person estimate vs. ground truth while the estimator reports a valid track; plus *coverage* = fraction of time with a valid track |
| Sensor benefit (ablation) | the same KPIs for camera-only, LiDAR-only, thermal-only and fused EKFs on **identical** runs, and in a low-light building |
| Re-acquisition | after each loss of contact: success (re-acquired within 90 s) and time to re-acquire, **with vs. without** security cameras |
| Mission | success rate and time-to-hit (find → follow → tag) over N = 5 runs per condition, with vs. without security cameras |

# 2. System overview

**Simulation.** The building (16 m × 10 m: one corridor, four rooms, five doors incl. an inner
door, nine pieces of furniture) is described once in `building.yaml`; a generator script produces
the Gazebo worlds (normal and low-light), and the same file gives every node the room polygons,
camera poses and the person's waypoint graph — one source of truth. Four fixed security cameras
watch the corridor and three rooms; **room SW deliberately has no camera** (a realistic blind spot).
The *person* is a 1.75 m cylinder in a bright magenta suit at 310 K, moved kinematically by our
`person_mover` node: a seeded random walk on the waypoint graph at 0.32 m/s with pauses and, to
create genuine losses of contact, random **sprints at 1.0 m/s** (faster than the robot's 0.45 m/s).

**Robot.** TurtleBot3 Waffle (from `nav2_minimal_tb3_sim`) with our own SDF: 360° GPU LiDAR at
10 Hz, RGB-D camera (320×240, 69° FOV, 10 Hz), thermal camera (160×120, L16, 10 Hz), IMU, diff
drive, a 2-DOF pan-tilt water gun driven by joint position controllers, and a ground-truth odometry
publisher for evaluation. (We also fixed a bug of the stock model: its IMU link was not attached
to the robot, so the IMU always read zero and made `robot_localization` diverge.)

**Software.** Figure 1 shows the ROS graph. Standard components: `ros_gz_bridge`,
`robot_localization` (EKF fusing wheel odometry and IMU yaw rate → `odom→base_footprint`),
`slam_toolbox` (map built once by a scripted tour, Figure 2), `map_server` + AMCL, Nav2 (NavFn
planner, MPPI controller, Spin behaviour). Our packages: `pursuit_perception` (three detectors,
target EKF, security monitor), `pursuit_behavior` (state machine, water-gun controller, simulated
person, spray referee), `pursuit_eval` (logger, batch runner, analysis). Everything starts with
`ros2 launch pursuit_bringup demo.launch.py`; launch arguments toggle sensors, security cameras,
spraying and lighting for the ablation.

**Changes from the proposal.** We used ROS 2 Jazzy + Gazebo Harmonic instead of Humble + Fortress
(what runs natively on Ubuntu 24.04), a TurtleBot3 Waffle with our own sensor and water-gun SDF
instead of a TurtleBot4 (whose simulation is not packaged for Jazzy), and a colour (HSV) + depth
person detector instead of YOLO (the simulated person is a simple model). The water gun is
simulated and scored with a ray-cast referee. In the code the water gun keeps its generic robotics
names (`turret_controller`, `shot_referee`, launch argument `fire`).

![ROS node graph (green: our nodes, blue: standard stack, red: simulation-side helpers that see ground truth, yellow: evaluation).](../figures/node_graph_tb.png){width=100%}

![Left: map built with slam_toolbox (black) with the true walls from `building.yaml` overlaid in red — the map is aligned with the world frame to within one cell. Right: views of the robot camera, depth, thermal image and the four security cameras.](../figures/map_and_views.png){width=100%}

# 3. Methods

## 3.1 Detectors (all output range/bearing in the map frame)

* **RGB-D camera.** HSV segmentation of the suit (H ∈ [135,170], S ≥ 110, V ≥ 60), morphological
  opening, connected components (≥ 25 px). Bearing from the blob centroid column with the pinhole
  model, range from the median depth inside the blob plus the body radius.
* **2D LiDAR.** Scan segmentation at range jumps (> 0.15 m + 3 % of range) into clusters of ≥ 3
  points; a cluster is a *person candidate* if its width is 0.15–0.75 m and fewer than 30 % of its
  points fall within 0.12 m of an occupied *or unknown* cell of the static map (walls and furniture
  are mapped; the unseen inside of furniture is unknown, and edges of it produced "ghost" people
  until unknown cells were treated as static). Range/bearing to the cluster centre, corrected by 0.7·r for the
  visible arc.
* **Thermal camera.** Gazebo's thermal sensor gives temperature/0.01 K per pixel; pixels above
  303 K are segmented. Bearing from the centroid; a **coarse range** from the silhouette height
  (pinhole: r = f·H / h_px with known person height H; when the head is clipped at close range,
  from the feet row and the sensor height, plus the body radius because the lowest hot pixel is
  the *front* edge of the body — omitting it made thermal ranges 20–27 % too short below 3.5 m).
* **Robot pose at the sensor time stamp.** Each measurement is converted to the map frame with the
  robot pose *at the sensor stamp*, interpolated from a 5 s history of `/odometry/filtered` and
  composed with AMCL's latest `map→odom`; if the odometry history does not reach the stamp
  (> 0.12 s), the measurement is dropped rather than guessed. The RGB image is paired with the depth
  image of the *same* stamp. (Lessons in §4.6.)

## 3.2 Target EKF

State $x=[p_x,p_y,v_x,v_y]^T$ in the map frame, constant-velocity model with white-acceleration
process noise ($\sigma_a = 0.6$ m/s²). Every detector candidate is a range/bearing measurement from
the sensor origin $s$:
$$h(x)=\begin{bmatrix}\sqrt{(p_x-s_x)^2+(p_y-s_y)^2}\\ \operatorname{atan2}(p_y-s_y,\;p_x-s_x)\end{bmatrix},$$
non-linear, hence the EKF update with Jacobian $H=\partial h/\partial x$; thermal detections without
a range use only the bearing row (bearing-only update). Measurement noise: camera
$\sigma_r=0.08+0.06r$, $\sigma_\theta=1.5°$; LiDAR $\sigma_r=0.06$ m, $\sigma_\theta=1.5°$; thermal
$\sigma_r=0.1r$, $\sigma_\theta=2°$. **Data association:** nearest candidate in Mahalanobis distance
inside a χ² gate (99 %). **Track management:** status *tracking* if updated within the last 1 s,
otherwise *lost* (the estimate coasts with decaying velocity, τ = 2 s); the track is dropped when the
position σ exceeds 4 m. **Identity rule:** a LiDAR cluster carries no identity (in early runs the
fused filter locked onto chair edges and wall ends), so LiDAR may only update a track that the camera
or thermal camera confirmed within the last 4 s, and tracks are started, or re-acquired after a
loss, only from a *ranged* camera/thermal detection, at which the filter is restarted. (Only the
LiDAR-only ablation filter initialises from LiDAR, after 3 consistent scans.) The covariance update
uses the Joseph form and speed is clamped to 2 m/s. The same node is launched four times on the same
data: fused (drives the robot) and three single-sensor "shadow" filters for the ablation.

## 3.3 Security-camera monitor

Same colour detector on the four fixed 320×240 cameras (4 Hz). The lowest blob pixel (the feet)
is back-projected through the known camera pose onto the floor plane $z=0$; the resulting point
gives the **room** (point-in-polygon on `building.yaml`) and a floor position that the robot can
navigate to.

## 3.4 Pursuit behaviour (Figure 3)

`pursuit_manager` runs at 5 Hz. **FOLLOW** sends Nav2 `NavigateToPose` goals 1.2 m behind the
person's position predicted 0.8 s ahead (re-sent when the goal moves > 0.4 m); goals are snapped to
free space; when closer than 1.45 m the robot only turns to face the person. After 2 s without
updates it goes to **LAST_KNOWN** (drive to the coasting estimate), then — if a security camera
saw the person within the last 3 s — **GO_TO_ROOM** to the reported floor position, otherwise
**SEARCH** (Nav2 Spin 360°) and **PATROL** (nearest not-recently-visited room). Any valid track
returns to FOLLOW. Without security cameras, LAST_KNOWN → SEARCH → PATROL is the only strategy.

![Pursuit state machine.](../figures/state_machine.png){width=92%}

## 3.5 Water gun, spraying and hit check

`turret_controller` aims pan/tilt at the torso (1.1 m) of the estimate, leading by the water jet
flight time (8 m/s). The manager sprays when the person is between 0.6 and 3 m away, the map ray-cast from robot to
estimate is free (line of sight) and the aim error (from joint states) is < 4°, with a 2 s
cooldown. The **referee** (simulation side, uses ground truth) reconstructs the spray ray from the
*true* robot pose and the *actual* joint angles, advances the true person by the flight time,
intersects the ray with the body cylinder (r = 0.22 m, 0–1.75 m) and ray-casts the occupancy grid
for walls: HIT if the body is reached first, within 4 m, and in front of the nozzle.

# 4. Results

## 4.1 Protocol

Five conditions × five seeded runs (seed = run index + 1, so `tracking`/`nocams`/`lowlight` see the
same person behaviour): **tracking** (follow only, all sensors, security cameras on, 240 s),
**nocams** (same without security cameras), **lowlight** (same in the dark building), **mission** and
**mission_nocams** (person starts hidden in a room, the robot must find, follow and tag it; 300 s
budget). Three simulations ran in parallel, isolated by `ROS_DOMAIN_ID`/`GZ_PARTITION`, at a
real-time factor of about 1. All errors are against simulator ground truth; `run_trials.py` +
`analyze.py` regenerate every number and plot below (`results/kpi_tables.md`).

## 4.2 Detectors

| sensor (tracking runs) | detections | median error | p95 | > 1 m off (false / ghost) |
|---|---|---|---|---|
| RGB-D camera | 6 856 | 0.08 m | 0.19 m | 0.0 % |
| 2D LiDAR | 11 283 | 0.09 m | 0.24 m | 4.4 % |
| thermal camera | 6 634 | 0.13 m | 0.30 m | 0.1 % |

Each raw detection is precise; the differences are *identity* and *coverage*. The LiDAR sees 360°
but 4.4 % of its candidates are not the person (furniture edges, door frames, map imperfections).
The camera never produced a false positive (a magenta suit is an easy target, the main
simplification of this project). The thermal camera's range comes from the silhouette size and is
coarser, but it works in the dark.

## 4.3 Tracking accuracy and sensor ablation

| condition | estimator | RMSE [m] | median [m] | p95 [m] | time with track [%] |
|---|---|---|---|---|---|
| tracking | **fused** | 0.25 ± 0.02 | 0.10 | 0.36 | **67.4 ± 3.7** |
| | camera only | 0.21 ± 0.01 | 0.10 | 0.37 | 61.2 ± 3.8 |
| | LiDAR only | 1.36 ± 0.43 | 0.10 | 1.40 | 64.2 ± 8.6 |
| | thermal only | 0.25 ± 0.02 | 0.15 | 0.46 | 61.3 ± 3.3 |
| lowlight | **fused** | 0.22 ± 0.03 | 0.10 | 0.26 | **66.3 ± 18.4** |
| | camera only | – | – | – | 0.0 |
| | LiDAR only | 1.02 ± 0.33 | 0.10 | 0.96 | 60.8 ± 17.3 |
| | thermal only | 0.25 ± 0.04 | 0.15 | 0.42 | 57.6 ± 18.1 |

(mean ± std over 5 runs; "time with track" is the fraction of the run in which the filter reports
*tracking*. The robot drives on the fused filter; the single-sensor filters see exactly the same
data.)

![Sensor ablation: RMSE while tracking (left) and time with a valid track (right).](../../results/plots/ablation_tracking.png){width=100%}

* **Fusion buys coverage, not accuracy.** The fused filter has a track more often than any single
  sensor (+6 percentage points vs the camera, +3 vs the LiDAR; +6–9 in the dark), because the LiDAR (360°) carries the track while the person is
  beside or behind the robot, and the identity rule keeps it honest. Pooled over all runs, the
  camera and the fused filter both track 60.8 % of the time, with RMSE 0.20 m vs 0.23 m. In the
  extra 6.6 % that only the fused filter covers, its median error is still 0.10 m.
* **Camera-only is slightly more accurate while it tracks.** It only tracks in the easy moments
  (person in view), and fusing the coarser thermal range and the occasional LiDAR ghost costs a
  few centimetres. The median is identical (0.10 m).
* **LiDAR alone is not enough.** Its median is as good as the camera's, but without identity it
  follows chair edges for seconds at a time: RMSE 1.0–1.4 m.
* **In the dark** the camera (and the colour-based security cameras) see nothing. The fused filter
  falls back to thermal + LiDAR and keeps the same accuracy (RMSE 0.22 m) and coverage. That is
  why the thermal camera is there.

![One tracking run: ground truth (magenta), fused estimate, robot path; right: error of every estimator over time, shaded where the robot was not in FOLLOW.](../../results/plots/tracking_run_0.png){width=100%}

## 4.4 Re-acquisition with and without the security cameras

| condition | losses | re-acquired ≤ 90 s | median time | long losses (> 5 s) re-acquired | time with track |
|---|---|---|---|---|---|
| with cameras | 39 | **100 %** | 7.0 s | **24/24 (100 %)** | **67.4 ± 3.7 %** |
| without cameras | 33 | 94 % | 5.2 s | 16/18 (89 %) | 57.4 ± 16.4 % |
| low light (cameras blind) | 27 | 93 % | 2.8 s | 9/11 (82 %) | 66.3 ± 18.4 % |

The person's sprints (1 m/s vs 0.45 m/s for the robot) cause 6–8 losses per run. Short losses are
recovered by the EKF's coasting prediction alone: LAST_KNOWN, then a spin. With the security cameras
**every** loss was recovered, and the robot spent 10 percentage points more of the run with a track.
Without them, two losses (140 s and 90 s) were never recovered: the robot patrolled the wrong
rooms. The cameras do not make the *typical* re-acquisition faster. Driving to the reported room
takes a few seconds longer than spinning on the spot, which is why the median is slightly higher.
What they remove is the long tail (Figure below). Low light behaves like "no cameras", because the
security cameras use the same colour detector. The 4 security cameras placed the person in the
correct room in **98.6 %** of 7 648 reports, with a median floor-position error of **0.14 m**.

![Fraction of long losses (> 5 s) re-acquired vs time since contact was lost.](../../results/plots/reacquisition.png){width=62%}

## 4.5 Mission: find, follow and tag

| condition | success | time-to-hit [s] | first contact [s] | sprays / hits |
|---|---|---|---|---|
| with security cameras | **5/5** | **22.6 ± 11.1** | 17.8 | 5 / 5 |
| without security cameras | 5/5 | 37.5 ± 18.7 | 22.9 | 6 / 5 |

Both variants complete every mission within the 300 s budget, but with the cameras the robot tags
the person **1.7× sooner on average**. The runs are paired: the same seed and hidden start room for
both variants. The camera-assisted robot was faster in **all 5 pairs** (18.6 vs 23.4 s, 41.6 vs
47.0, 18.8 vs 66.6, 8.0 vs 12.8, 26.2 vs 37.8). With only five pairs the spread is large, so we
report the effect without claiming statistical significance. Without the cameras the robot has
to search room by room (SEARCH → PATROL); with them it drives straight to the room a camera
reports. Over both conditions, 10 of 11 sprays hit (91 %), at 1.0–2.9 m range, mid-torso height
(z = 0.94–1.11 m) and a median miss distance of 0.05 m from the body axis. The single miss passed
0.24 m beside the body.

![Mission success vs time: fraction of the 5 missions completed (target tagged) after t seconds.](../../results/plots/mission_cdf.png){width=60%}

## 4.6 What went wrong on the way (and what we learned)

* **Time stamps matter more than the filter.** The first version looked up the robot pose with
  Python TF at the image stamp; most lookups failed with extrapolation errors and fell back to a
  stale transform. While the robot turned, bearings were off by 18–28° and the fused RMSE was
  **7.8 m**. With our own pose history interpolated at the stamp, the bearing error dropped to
  ~1.3° and the RMSE to **0.15 m** on a single run.
* **Load changes behaviour.** With three parallel simulations the RMSE climbed back to 1.4–1.8 m.
  We found three causes. Gazebo silently rendered all sensors on the CPU (fixed with
  `--headless-rendering`). `/clock` arrived at 500 Hz and cost every Python node ~30 % of a core
  (fixed with a C++ throttle to 100 Hz). RGB frames were paired with a *later* depth frame (fixed by
  stamp matching). We also stopped extrapolating stale poses.
* **LiDAR ghosts.** The fused filter locked onto furniture edges (unknown cells in the SLAM map)
  and then rejected the camera's correct detections as outliers. This led to the identity rule
  (§3.2) and to treating unknown map cells as static.
* **A biased sensor hurts fusion.** Raw-detection logging showed thermal ranges 20–27 % short below
  3.5 m. Adding the body radius in the feet-row formula removed the bias and cut the thermal-only
  RMSE from 0.44 m to 0.25 m.
* **Degenerate hits.** The simulated person has no collision, so it could walk into the robot, and
  two early "hits" were scored at 0.2 m range with the nozzle inside the body. We now require a
  minimum range of 0.6 m to spray, and the referee rejects such sprays.

# 5. Conclusion

We built and evaluated a complete pursuit system in simulation that starts with one launch
command. A TurtleBot3-based robot detects a person with an RGB-D camera, a 2D LiDAR and a thermal
camera, fuses them in a range/bearing EKF, follows the person with Nav2, re-acquires them with
the help of four building security cameras, and tags them with a pan-tilt water gun. Over 25
evaluated runs:

* **Tracking**: fused RMSE **0.25 m** (median 0.10 m) with a valid track **67 %** of the time,
  6 percentage points more than the best single appearance sensor. The single-sensor ablation shows
  why: the camera is the most precise, the LiDAR adds 360° coverage but no identity (alone: RMSE
  1.4 m), and the thermal camera keeps the system working in the dark (fused RMSE 0.22 m in low
  light).
* **Security cameras**: 100 % of 39 losses re-acquired vs 94 % without, all long losses vs 89 %,
  and 10 percentage points more time with a track. Room classification was 98.6 % correct.
* **Mission**: 5/5 with and without the cameras, but **1.7× faster** with them (22.6 s vs 37.5 s
  to the hit, faster in all 5 paired runs); 10 of 11 sprays hit.

**Limitations.** The person is a coloured cylinder moved kinematically, and colour segmentation
is far easier than real person detection. There is only one person, so no data-association
ambiguity between people. The camera re-acquisition fails in the dark, because the security
cameras are RGB. Five runs per condition give clear trends but wide confidence intervals.
Everything is simulated, including the spray.

**Future work.** A learned detector (YOLO) with re-identification and thermal security cameras;
multi-target tracking (JPDA/MHT) with several people; an interacting-multiple-model filter for
walk/sprint/turn; intercepting the person along the building graph instead of following; and a
test on a real TurtleBot 4.

# AI assistance statement

We used Anthropic's Claude Opus 5.5 model as a support tool for parts of the code implementation and for academic language editing of this report. All design decisions, experiments and results were reviewed by the team.

# Team contributions

* **Halil İbrahim Sayım** – perception and target fusion (detectors, EKF, sensor ablation); report and slides, alignment with the proposal, Git repository; presents Part 2 (perception & fusion).
* **Ömer Kayra Bekar** – simulation world, robot model and ROS 2 system architecture (Nav2/AMCL, launch), implementation and evaluation runs; presents Part 1 (problem & system).
* **Mustafa Enes Kuday** – behaviour and results analysis (state machine, security-camera re-acquisition, mission KPIs, demo); presents Part 3 (behaviour, results & demo).

Code: <https://github.com/hallibosym/me48b-pursuit-robot> — one Git repository with all ROS 2 packages, README with setup/build/run, `results/` with
raw KPI tables. Every number in this report is reproduced by
`run_trials.py --exp tracking nocams mission mission_nocams lowlight --runs 5` + `analyze.py`.
