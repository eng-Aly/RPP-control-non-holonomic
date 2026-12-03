<div align="center">

<img src="assets/banner.svg" alt="Regulated Pure Pursuit for non-holonomic robots" width="100%"/>

<br/>

![ROS 2](https://img.shields.io/badge/ROS_2-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![Non-holonomic](https://img.shields.io/badge/Robot-Non--Holonomic-0ea5e9?style=for-the-badge)
![Slip aware](https://img.shields.io/badge/Control-Slip--Aware-f43f5e?style=for-the-badge)
![License](https://img.shields.io/badge/Based_on-Nav2_RPP_(Apache--2.0)-64748b?style=for-the-badge)

### A slip-compensated **Regulated Pure Pursuit** controller for ROS 2, plus the kinematics and wheel-level PID that put it on real hardware.

[Demo](#-demo) · [Features](#-features) · [Architecture](#-architecture) · [Quick start](#-quick-start) · [Controller](#-the-controller) · [Kinematics](#-kinematics-package) · [Low-level PID](#-low-level-wheel-pid)

</div>

---

## 🎬 Demo

<div align="center">

<img src="assets/maze_demo.gif" alt="Robot following a path through a walled maze in simulation" width="640"/>

<sub>Path tracking through a walled maze in simulation.</sub>

</div>

---

## ✨ Features

| | |
|---|---|
| 🎯 **Pure pursuit core** | Interpolated lookahead point, classic curvature `κ = 2y / L²`, velocity-scaled lookahead |
| 🛞 **Slip compensation** | Composite slip indicator (cross-track error, its rate, command-vs-odom gap) that stretches the lookahead and slows the robot |
| 🧭 **Stanley-style correction** | Cross-track and heading error fed back into curvature so the robot returns to the path instead of cutting corners |
| 🐢 **Regulated speed** | Cascaded slowdown for tight curvature, slip, large cross-track error and goal approach, with accel/decel limits |
| 🔁 **Robust path tracking** | Monotonic closest-point search that widens automatically after large drift |
| 🔬 **Tuning topics built in** | `/debug/slip_indicator` and `/debug/cross_track_error` for live plotting |
| ⚙️ **Kinematics for many chassis** | Forward and inverse kinematics for differential (2 and 4 wheel), mecanum and omni (3 and 4 wheel) |
| 🔌 **Real hardware ready** | Wheel PID loop driving a Cytron motor driver with feedback from 4 AMT encoders |
| 🧪 **Path test suite** | Seven ready-made test paths to exercise the controller without a planner |

---

## 🏗 Architecture

```mermaid
flowchart LR
    P["/path<br/><sub>nav_msgs/Path</sub>"] --> C
    O["/odometry/local<br/><sub>nav_msgs/Odometry</sub>"] --> C
    C["🎯 Regulated Pure Pursuit<br/><sub>pure_pursuit_node.py</sub>"] -- "/cmd_vel" --> K
    K["📐 Inverse kinematics<br/><sub>robot_kinematics_pkg</sub>"] -- "wheel_setpoints" --> PID
    PID["🎛 Wheel PID<br/><sub>low-level</sub>"] --> D["⚡ Cytron driver"]
    D --> M(("⚙️ Motors"))
    E["🔄 4× AMT encoders"] --> PID
    C -.-> DBG["/lookahead_point<br/>/debug/slip_indicator<br/>/debug/cross_track_error"]
```

---

## 🚀 Quick start

```bash
# 1. Clone into your ROS 2 workspace
cd ~/ros2_ws/src
git clone https://github.com/<your-username>/RPP-control-non-holonmic.git

# 2. Build (kinematics package)
cd ~/ros2_ws && colcon build && source install/setup.bash

# 3. Run the controller
python3 pure_pursuit_node.py

# 4. In another terminal, publish a test path
python3 test_pure_pursuit.py --mode circle
```

Open **RViz2**, set the fixed frame to `odom`, and add `Path` and `Odometry` displays.

### Test paths

`test_pure_pursuit.py` publishes a path on `/path` (frame `odom`, every 0.5 s):

| `--mode` | Shape | Good for testing |
|---|---|---|
| `simple` | 3 m straight line | Smoke test, goal stop |
| `curve` | Gentle parabola `y = -0.1x²` | Basic tracking |
| `circle` | 5 m radius circle | Constant curvature |
| `s_curve` | Sine wave | Alternating turns |
| `l_shape` | 10 m + 10 m, 90° corner | Sharp corner behavior |
| `u_turn` | Straight, half circle, straight back | Tight turn and reversal of direction |
| `figure8` | Lemniscate-style figure eight | Self-crossing paths |

---

## 👁 Visualizing in RViz

<div align="center">

<img src="assets/rviz_path_following.png" alt="RViz showing the reference path in green and the robot odometry trail in red" width="760"/>

<sub>Reference path (green) and robot odometry trail (red) in RViz, fixed frame <code>odom</code>.</sub>

</div>

---

## 🎯 The controller

`pure_pursuit_node.py` is a drop-in Regulated Pure Pursuit node derived from the Nav2 implementation, extended with real-world slip handling.

### How a control cycle works

1. **Path-frame error.** Signed cross-track error and heading error at the closest path segment.
2. **Slip estimate.** Three signals blended and smoothed into one value in `[0, 1]`.
3. **Closest point.** Monotonic search, with a wider backward window when drift is large.
4. **Lookahead.** Velocity-scaled, then stretched by the slip indicator.
5. **Curvature.** Pure pursuit plus path-error correction.
6. **Speed.** Cascaded regulation, acceleration limits, clamp.
7. **Output.** `v` and `ω = κ·v`, clamped to `max_angular_vel`.

### The math

**Pure pursuit curvature** for a lookahead point at `(x_r, y_r)` in the robot frame:

$$\kappa_{pp} = \frac{2\,y_r}{x_r^2 + y_r^2}$$

**Path-error correction** (Stanley-inspired), capped at `max_error_correction`:

$$\omega_{corr} = -k_{cte}\,\text{CTE} + k_{he}\,\psi_e \qquad \kappa_{corr} = \frac{\omega_{corr}}{\max(v,\,v_{min})}$$

$$\kappa_{total} = \kappa_{pp} + \kappa_{corr}$$

**Composite slip indicator:**

$$\text{slip}_{raw} = 0.4\,S_1 + 0.3\,S_2 + 0.3\,S_3 \qquad \text{slip} \leftarrow 0.2\,\text{slip}_{raw} + 0.8\,\text{slip}$$

| Signal | Meaning |
|---|---|
| `S1` | Cross-track error magnitude, normalized by `cte_speed_reduction_limit` |
| `S2` | Rate of change of cross-track error (the robot is drifting *now*) |
| `S3` | Commanded speed minus odometry speed |

**Slip-adaptive lookahead:** `ld = ld_nominal · (1 + slip · slip_lookahead_gain)`

### Velocity pipeline

```
desired_linear_vel
   → curvature regulation      (slow on tight turns)
   → slip reduction            (slow when slipping)
   → cross-track reduction     (slow when far from the path)
   → goal approach ramp
   → accel / decel limits
   → clamp to [min_linear_vel, max_linear_vel]
```

### ROS 2 interface

| Direction | Topic | Type | Notes |
|---|---|---|---|
| Sub | `/path` | `nav_msgs/Path` | Reference path |
| Sub | `/odometry/local` | `nav_msgs/Odometry` | Robot pose and twist |
| Pub | `/cmd_vel` | `geometry_msgs/Twist` | `TwistStamped` when `use_stamped_twist:=true` (use for simulation) |
| Pub | `/lookahead_point` | `geometry_msgs/PointStamped` | Visualize the carrot in RViz |
| Pub | `/debug/slip_indicator` | `std_msgs/Float64` | Tuning aid |
| Pub | `/debug/cross_track_error` | `std_msgs/Float64` | Tuning aid, positive = robot left of path |

### Key parameters

| Parameter | Default | Description |
|---|---|---|
| `desired_linear_vel` | `0.7` | Cruise speed (m/s) |
| `min_linear_vel` / `max_linear_vel` | `0.4` / `1.0` | Speed clamp (m/s) |
| `max_angular_vel` | `1.5` | Angular speed clamp (rad/s) |
| `lookahead_dist` | `0.6` | Fixed lookahead (m), used when velocity scaling is off |
| `min_lookahead_dist` / `max_lookahead_dist` | `0.3` / `0.9` | Lookahead bounds (m) |
| `use_velocity_scaled_lookahead` | `true` | Lookahead = speed × `lookahead_time` (1.5 s) |
| `max_linear_accel` / `max_linear_decel` | `2.5` / `2.5` | Ramp limits (m/s²) |
| `regulated_linear_scaling_min_radius` | `0.90` | Start slowing below this turn radius (m) |
| `use_rotate_to_heading` | `false` | Rotate in place for large heading errors |
| `use_slip_compensation` | `true` | Enable slip indicator and its effects |
| `slip_vel_scale_factor` | `0.60` | Fraction of speed kept under full slip |
| `slip_lookahead_gain` | `0.50` | How much slip stretches the lookahead |
| `use_path_error_correction` | `true` | Enable CTE and heading correction |
| `cross_track_error_gain` | `0.50` | `k_cte` (rad/s per m) |
| `heading_error_gain` | `0.30` | `k_he` (rad/s per rad) |
| `max_error_correction` | `0.80` | Cap on `|κ_corr|` (1/m) |
| `cte_speed_reduction_start` / `_limit` | `0.30` / `1.50` | Cross-track range over which speed drops to `min_linear_vel` (m) |
| `goal_dist_tol_x` / `goal_dist_tol_y` | `0.30` / `0.70` | Per-axis goal tolerance (m) |
| `control_frequency` | `10.0` | Control loop rate (Hz) |

Override any of them at launch:

```bash
python3 pure_pursuit_node.py --ros-args \
  -p desired_linear_vel:=0.5 \
  -p use_stamped_twist:=true
```

### Tuning with the debug topics

```bash
ros2 topic echo /debug/slip_indicator
ros2 topic echo /debug/cross_track_error
```

The node also logs a throttled warning whenever the slip indicator exceeds `slip_ratio_threshold` (default `0.30`).

---

## 📐 Kinematics package

`robot_kinematics_pkg` provides forward and inverse kinematics for the chassis types used across our robots. Every script is a ROS 2 executable:

```bash
ros2 run robot_kinematics_pkg <executable>
```

| Chassis | Forward | Inverse |
|---|---|---|
| **Omni (ROS node)** | `kinematics` | |
| **Omni, 3 wheel** | `omni3_forward` | `omni3_invers` |
| **Omni, 4 wheel** | `omni4_forward` | `omni4_invers` |
| **Mecanum** | `mecanum_forward` | `mecanum_invers` |
| **Differential, 4 wheel** | `diff_forward` | `diff_invers` |
| **Differential, 2 wheel** | `diff_2wheels_forward` | `diff_2wheels_invers` |

**Robot-specific variants**

| Robot | Executables |
|---|---|
| **R1** | `diff_forward_r1`, `diff_invers_r1`, `diff_invers_new_r1` |
| **R2** | `mecanum_invers_r2` |

---

## 🎛 Low-level wheel PID

The low-level script closes the loop on each wheel:

- **Input:** subscribes to the `wheel_setpoints` topic.
- **Feedback:** 4 × AMT encoders, one per wheel.
- **Control:** a PID per wheel on the setpoint.
- **Output:** drives a **Cytron motor driver**.

This is the last stage of the chain: pure pursuit produces `/cmd_vel`, the inverse kinematics turn it into per-wheel setpoints, and the PID makes the wheels follow them.

---

## 🙏 Acknowledgements

The controller is based on the [Nav2 Regulated Pure Pursuit controller](https://github.com/ros-navigation/navigation2/tree/main/nav2_regulated_pure_pursuit_controller) (Copyright © 2020 Shrijit Singh and Samsung Research America, Apache License 2.0), enhanced with slip compensation and path-error correction.

<div align="center">

<sub>Built for robots that can't strafe, and still need to hit the line.</sub>

</div>
