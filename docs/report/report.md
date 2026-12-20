---
title: "Multi-Sensor Person Tracking and Pursuit Robot with Building-Wide Camera Assistance"
subtitle: "ME 48B – Introduction to Mobile Robotics, Term Project Report"
author: "[Member 1], [Member 2], [Member 3], [Member 4] — Boğaziçi University"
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
person with a simulated non-lethal launcher on a pan-tilt turret. The whole system runs in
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
drive, a 2-DOF pan-tilt turret driven by joint position controllers, and a ground-truth odometry
publisher for evaluation. (We also fixed a bug of the stock model: its IMU link was not attached
to the robot, so the IMU always read zero and made `robot_localization` diverge.)

**Software.** Figure 1 shows the ROS graph. Standard components: `ros_gz_bridge`,
`robot_localization` (EKF fusing wheel odometry and IMU yaw rate → `odom→base_footprint`),
`slam_toolbox` (map built once by a scripted tour, Figure 2), `map_server` + AMCL, Nav2 (NavFn
planner, MPPI controller, Spin behaviour). Our packages: `pursuit_perception` (three detectors,
target EKF, security monitor), `pursuit_behavior` (state machine, turret controller, simulated
person, shot referee), `pursuit_eval` (logger, batch runner, analysis). Everything starts with
`ros2 launch pursuit_bringup demo.launch.py`; launch arguments toggle sensors, security cameras,
firing and lighting for the ablation.

![ROS node graph (green: our nodes, blue: standard stack, red: simulation-side helpers that see ground truth, yellow: evaluation).](../figures/node_graph.png){width=100%}

![Left: map built with slam_toolbox (black) with the true walls from `building.yaml` overlaid in red — the map is aligned with the world frame to within one cell. Right: views of the robot camera, depth, thermal image and the four security cameras.](../figures/map_and_views.png){width=100%}

# 3. Methods

## 3.1 Detectors (all output range/bearing in the map frame)

* **RGB-D camera.** HSV segmentation of the suit (H ∈ [135,170], S ≥ 110, V ≥ 60), morphological
  opening, connected components (≥ 25 px). Bearing from the blob centroid column with the pinhole
  model, range from the median depth inside the blob plus the body radius.
* **2D LiDAR.** Scan segmentation at range jumps (> 0.15 m + 3 % of range) into clusters of ≥ 3
  points; a cluster is a *person candidate* if its width is 0.15–0.75 m and fewer than 30 % of its
  points fall within 0.12 m of an occupied cell of the static map (walls and furniture are mapped,
  so only unmapped objects remain). Range/bearing to the cluster centre, corrected by 0.7·r for the
  visible arc.
* **Thermal camera.** Gazebo's thermal sensor gives temperature/0.01 K per pixel; pixels above
  303 K are segmented. Bearing from the centroid; a **coarse range** from the silhouette height
  (pinhole: r = f·H / h_px with known person height H, or from the feet row and the camera height
  when the head is clipped).
* **Robot pose at the sensor time stamp.** Each measurement is converted to the map frame with the
  robot pose *at the sensor stamp*, interpolated from a 5 s history of `/odometry/filtered` and
  composed with AMCL's latest `map→odom`. (Our first version used Python TF lookups at the stamp;
  most of them hit extrapolation errors and fell back to a stale transform, which produced
  bearing errors of 18–28° while turning — see §4.4.)

## 3.2 Target EKF

State $x=[p_x,p_y,v_x,v_y]^T$ in the map frame, constant-velocity model with white-acceleration
process noise ($\sigma_a = 0.6$ m/s²). Every detector candidate is a range/bearing measurement from
the sensor origin $s$:
$$h(x)=\begin{bmatrix}\sqrt{(p_x-s_x)^2+(p_y-s_y)^2}\\ \operatorname{atan2}(p_y-s_y,\;p_x-s_x)\end{bmatrix},$$
non-linear, hence the EKF update with Jacobian $H=\partial h/\partial x$; thermal detections without
a range use only the bearing row (bearing-only update). Measurement noise: camera
$\sigma_r=0.08+0.06r$, $\sigma_\theta=1.5°$; LiDAR $\sigma_r=0.06$ m, $\sigma_\theta=1.5°$; thermal
$\sigma_r=0.25r$, $\sigma_\theta=2°$. **Data association:** nearest candidate in Mahalanobis distance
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

## 3.5 Turret, firing and hit check

`turret_controller` aims pan/tilt at the torso (1.1 m) of the estimate, leading by the projectile
flight time (8 m/s). The manager fires when the person is within 3 m, the map ray-cast from robot to
estimate is free (line of sight) and the aim error (from joint states) is < 4°, with a 2 s
cooldown. The **referee** (simulation side, uses ground truth) reconstructs the shot ray from the
*true* robot pose and the *actual* joint angles, advances the true person by the flight time,
intersects the ray with the body cylinder (r = 0.22 m, 0–1.75 m) and ray-casts the occupancy grid
for walls: HIT if the body is reached first and within 4 m.

# 4. Results

RESULTS_PLACEHOLDER

# 5. Conclusion

CONCLUSION_PLACEHOLDER

# Team contributions

* [Member 1 – contribution]
* [Member 2 – contribution]
* [Member 3 – contribution]
* [Member 4 – contribution]

Code: one Git repository with all ROS 2 packages, README with setup/build/run, `results/` with
raw KPI tables. Every number in this report is reproduced by
`run_trials.py --exp tracking nocams mission mission_nocams lowlight --runs 5` + `analyze.py`.
