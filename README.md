# CHARGE Robot System — Technical Manual

## Table of Contents

1. [System Overview](#1-system-overview)
2. [Hardware Platform](#2-hardware-platform)
   - 2.1 [Custom PCB (490_Board)](#21-custom-pcb-490_board)
   - 2.2 [Sensors &amp; Peripherals](#22-sensors--peripherals)
3. [Software Architecture](#3-software-architecture)
   - 3.1 [Package Summary](#31-package-summary)
   - 3.2 [Two-Robot System Design](#32-two-robot-system-design)
   - 3.3 [TF Tree](#33-tf-tree)
4. [ROS2 Nodes Reference](#4-ros2-nodes-reference)
   - 4.1 [motor_driver](#41-motor_driver)
   - 4.2 [odom_driver](#42-odom_driver)
   - 4.3 [bno055_node](#43-bno055_node)
   - 4.4 [bno08x_driver](#44-bno08x_driver)
   - 4.5 [e_stop_relay](#45-e_stop_relay)
   - 4.6 [pose_relay](#46-pose_relay)
   - 4.7 [exploration_manager](#47-exploration_manager)
   - 4.8 [patrol_follower](#48-patrol_follower)
   - 4.9 [robot_handler](#49-robot_handler)
   - 4.10 [fire_detector_node](#410-fire_detector_node)
5. [Topics, Services &amp; Actions Reference](#5-topics-services--actions-reference)
6. [Launch Files](#6-launch-files)
7. [User Interface](#7-user-interface)
8. [Configuration &amp; Tuning](#8-configuration--tuning)
9. [Operation](#9-operation)

---

## 1. System Overview

CHARGE is a two-robot ROS2 system designed for autonomous indoor exploration, simultaneous localization and mapping (SLAM), and fire detection. It consists of:

- **Mapper Robot** (`charge_mapper`): Builds a live occupancy grid map using SLAM Toolbox and LiDAR, broadcasting its pose across a ROS2 domain bridge.
- **Patrol Robot** (`charge_patrol`): Autonomously follows the mapper, performs frontier-based exploration independently, and runs a YOLO-based fire detection pipeline on its camera feed.

Both robots share an identical hardware base built around a Raspberry Pi 5, a custom PCB, differential-drive motors, quadrature encoders, an RPLiDAR, and a BNO-series IMU.

```
┌─────────────────────────────────────────────────────┐
│                   charge_mapper                     │
│  RPLiDAR ──▶ SLAM Toolbox ──▶ /map, /pose          │
│  Encoders ──▶ odom_driver ──▶ /wheel/odom          │
│  IMU ──────▶ bno055_node ──▶ /imu/data             │
│  EKF ──────▶ /odometry/filtered                    │
│  pose_relay ──▶ /charge_mapper/pose                │
└──────────────────────┬──────────────────────────────┘
                       │ Domain Bridge
┌──────────────────────▼──────────────────────────────┐
│                   charge_patrol                     │
│  patrol_follower ◀── /charge_mapper/pose           │
│  exploration_manager ◀── /map                      │
│  fire_detector_node ◀── /image/compressed          │
│  robot_handler ◀── /robot_commands                 │
│  e_stop_relay ──▶ /cmd_vel ──▶ motor_driver        │
└─────────────────────────────────────────────────────┘
```

---

## 2. Hardware Platform

### 2.1 Custom PCB (490_Board)

The custom PCB integrates power regulation, motor driving, sensor I/O, and Raspberry Pi interfacing on a single board. KiCAD source files are in `PCB-Design-main/`.

#### Bill of Materials

| Ref                 | Value / Part         | Description                             |
| ------------------- | -------------------- | --------------------------------------- |
| J1                  | Phoenix 5.08mm       | Power input terminal block              |
| U1                  | RR511D1121           | Power switch                            |
| U2                  | L7805 (TO-220)       | 5 V linear regulator                    |
| U3                  | TPS5450DDAR          | DC-DC buck converter                    |
| U4                  | L298HN (TO-220-15)   | Dual H-bridge motor driver              |
| J7                  | 40-pin header        | Raspberry Pi 5 GPIO connector           |
| J2                  | 8-pin header         | GY-BNO055 IMU connector                 |
| J3, J4              | Phoenix 5.08mm       | Motor output terminal blocks            |
| J5, J6              | 4-pin header         | Motor encoder inputs (×2)              |
| M1, M2              | DC Motor             | Drive motors (×2)                      |
| D3–D10             | 1N4007               | Flyback diodes for L298HN (×8)         |
| D2                  | B540C                | Schottky diode (SMD, output protection) |
| D1                  | LED                  | Power/status indicator                  |
| L1                  | 15 µH SMD           | DC-DC converter inductor                |
| C9                  | 330 µF electrolytic | Bulk bulk input capacitor               |
| C2, C5              | 47 µF radial        | Filter capacitors                       |
| C7, C8              | 100 nF               | Decoupling capacitors                   |
| C1, C3, C4, C6, C10 | 0.01–4.7 µF        | Signal/feedback capacitors              |
| R1                  | Generic              | (see schematic)                         |
| R2                  | 10 kΩ               | Pull-up / feedback divider              |
| R3                  | 3.16 kΩ             | Feedback divider (TPS5450)              |

#### Power Architecture

```
External Supply ──▶ J1 ──▶ U1 (switch) ──▶ ┬──▶ U3 (TPS5450) ──▶ Motor rail
                                             └──▶ U2 (L7805) ──▶ 5 V logic rail ──▶ RPi 5 (J7)
```

The TPS5450 step-down converter supplies the motor driver rail. The L7805 provides a regulated 5 V for logic. Bulk filtering is provided by C9 (330 µF) and C2/C5 (47 µF).

#### Motor Driver (L298HN)

The L298HN dual H-bridge drives two DC motors via J3 and J4. Eight 1N4007 diodes (D3–D10) provide flyback protection on all bridge outputs. Enable and direction inputs are wired to the Raspberry Pi GPIO via J7.

#### Sensor Connectors

- **J2** (BNO055 IMU): 8-pin connector carrying I2C SDA, SCL, 3.3 V, GND, and auxiliary signals.
- **J5, J6** (Encoders): 4-pin headers per motor, carrying Phase A, Phase B, VCC, GND for quadrature encoder signals.

---

### 2.2 Sensors & Peripherals

| Device                    | Interface           | Address / Port   | ROS Topic                          |
| ------------------------- | ------------------- | ---------------- | ---------------------------------- |
| RPLiDAR C1                | USB (UART)          | `/dev/ttyUSB0` | `/scan`                          |
| BNO055 IMU                | I2C-1               | `0x29`         | `/imu/data`                      |
| BNO08x IMU (alt)          | I2C-7               | `0x4A`         | `/imu/data`, `/magnetic_field` |
| Quadrature Encoders (4×) | GPIO (lgpio chip 4) | See §4.2        | `/wheel/odom`                    |
| Camera                    | USB / CSI           | —               | `/image/compressed`              |

**Mechanical parameters (from firmware):**

| Parameter            | Value           |
| -------------------- | --------------- |
| Wheel radius         | 32.5 mm         |
| Wheelbase            | 600 mm          |
| Encoder CPR          | 1500 counts/rev |
| Motor PWM frequency  | 500 Hz          |
| PWM duty-cycle range | 40–100%        |

---

## 3. Software Architecture

### 3.1 Package Summary

| Package                            | Language | Purpose                                           |
| ---------------------------------- | -------- | ------------------------------------------------- |
| `drivers`                        | C++      | Low-level hardware: motors, encoders, IMU, e-stop |
| `bno08x_ros2_driver`             | C++      | Advanced BNO08x IMU driver (I2C, SH-2 protocol)   |
| `Exploration-samsam`             | C++      | Frontier-based autonomous exploration             |
| `patrol_follower`                | Python   | Follow mapper robot via Nav2                      |
| `robot_handler`                  | Python   | Remote command dispatcher                         |
| `ros-fire-detection`             | Python   | YOLO fire detection on camera stream              |
| `User-Interface-foxglove-branch` | React.js | Web dashboard (rosbridge)                         |

All C++ packages use `ament_cmake`; Python packages use `ament_python`. Both robots share the same packages; the `robot_bringup` launcher detects hostname to configure behavior per robot.

---

### 3.2 Two-Robot System Design

#### Mapper Robot (`charge_mapper`)

Responsible for building the map. Runs the full SLAM Toolbox pipeline and rebroadcasts its pose for the patrol robot.

Active nodes:

- `motor_driver`, `odom_driver`, `bno055_node` (or `bno08x_driver`)
- `e_stop_relay`
- `robot_state_publisher`, RPLiDAR driver
- `robot_localization` EKF (`/odometry/filtered`)
- `slam_toolbox` (async mode)
- `nav2_bringup` (with SLAM enabled)
- `pose_relay`
- `domain_bridge` (exports `/map`, `/charge_mapper/pose`, `/scan`)

#### Patrol Robot (`charge_patrol`)

Consumes the map and mapper pose. Runs exploration, following, and fire detection.

Active nodes:

- `motor_driver`, `odom_driver`, `bno055_node` (or `bno08x_driver`)
- `e_stop_relay`
- `robot_state_publisher`, RPLiDAR driver
- `robot_localization` EKF
- `domain_bridge` (imports `/map`, `/charge_mapper/pose`)
- `nav2` (navigation only, with AMCL localization)
- `exploration_manager`
- `patrol_follower`
- `robot_handler`
- `fire_detector_node`

---

### 3.3 TF Tree

```
map
 └── odom          (slam_toolbox on mapper | AMCL on patrol)
      └── base_link
           ├── laser     (static: +0.15 m Z)
           └── imu_link  (static: +0.06 m Z)
```

The EKF fuses `/wheel/odom` and `/imu/data` to produce `/odometry/filtered`, which feeds `slam_toolbox` and Nav2. When `odom_driver`'s `publish_tf` is `false` (default), the EKF is responsible for the `odom → base_link` transform.

---

## 4. ROS2 Nodes Reference

### 4.1 `motor_driver`

**Package**: `drivers`
**Source**: `src/motor_driver.cpp`
**Language**: C++

Converts `geometry_msgs/Twist` velocity commands into differential PWM motor signals via the lgpio library.

#### Subscriptions

| Topic        | Type                    | Description                                                       |
| ------------ | ----------------------- | ----------------------------------------------------------------- |
| `/cmd_vel` | `geometry_msgs/Twist` | Target linear (`linear.x`) and angular (`angular.z`) velocity |

#### GPIO Pin Mapping

| Signal          | GPIO (chip 4) |
| --------------- | ------------- |
| Left motor PWM  | 12            |
| Right motor PWM | 19            |
| Left forward    | 23            |
| Left backward   | 24            |
| Right forward   | 22            |
| Right backward  | 27            |

#### Control Law

```
left_speed  = linear.x - k * angular.z
right_speed = linear.x + k * angular.z   (k = 0.8)

PWM duty = map(|speed|, 0→1, 40%→100%)   # 40% deadband floor
Direction pins set by sign of speed
```

---

### 4.2 `odom_driver`

**Package**: `drivers`
**Source**: `src/odom_driver.cpp`
**Language**: C++

Reads four quadrature encoders (front + rear per side) and publishes wheel odometry at 50 Hz. A dedicated high-priority thread (`SCHED_FIFO`) polls the encoders to minimise missed counts.

#### Publications

| Topic           | Type                  | Description                                             |
| --------------- | --------------------- | ------------------------------------------------------- |
| `/wheel/odom` | `nav_msgs/Odometry` | Wheel-based pose and twist                              |
| `/tf`         | TF                    | `odom → base_link` (only when `publish_tf = true`) |

#### Parameters

| Parameter          | Default         | Description                                  |
| ------------------ | --------------- | -------------------------------------------- |
| `frame_id`       | `"odom"`      | Odometry frame                               |
| `child_frame_id` | `"base_link"` | Robot body frame                             |
| `publish_tf`     | `false`       | Publish TF directly (disable when using EKF) |

#### Encoder Pin Mapping

| Encoder     | Phase A | Phase B |
| ----------- | ------- | ------- |
| Front Left  | GPIO 6  | GPIO 5  |
| Front Right | GPIO 14 | GPIO 15 |
| Back Left   | GPIO 16 | GPIO 20 |
| Back Right  | GPIO 17 | GPIO 18 |

Counts from front and rear encoders are averaged per side before computing odometry.

#### Odometry Integration

```
dLeft  = (Δcounts_left  / CPR) × 2π × r_wheel
dRight = (Δcounts_right / CPR) × 2π × r_wheel
dS     = (dLeft + dRight) / 2
dTheta = (dRight - dLeft) / wheelbase

x += dS × cos(θ + dTheta/2)
y += dS × sin(θ + dTheta/2)
θ += dTheta
```

#### Covariance Configuration

| DoF              | Value | Meaning               |
| ---------------- | ----- | --------------------- |
| X, Y position    | 0.01  | High confidence       |
| Z position       | 9999  | Disabled (2D only)    |
| Roll, pitch, yaw | 0.02  | Low orientation noise |

---

### 4.3 `bno055_node`

**Package**: `drivers`
**Source**: `src/bno055_node.cpp`
**Language**: C++

Reads the BNO055 IMU over I2C and publishes orientation as a quaternion at 10 Hz. Operates in NDOF sensor-fusion mode (operation mode `0x0C`).

#### Publications

| Topic         | Type                | Description                                                                                 |
| ------------- | ------------------- | ------------------------------------------------------------------------------------------- |
| `/imu/data` | `sensor_msgs/Imu` | Quaternion orientation (angular velocity and linear acceleration fields present but unused) |

#### Parameters

| Parameter    | Default        | Description    |
| ------------ | -------------- | -------------- |
| `frame_id` | `"imu_link"` | IMU frame name |

#### Hardware Details

| Property                      | Value                  |
| ----------------------------- | ---------------------- |
| I2C bus                       | `/dev/i2c-1`         |
| I2C address                   | `0x29`               |
| Operation mode                | `0x0C` (NDOF fusion) |
| Axis remap                    | `0x21`               |
| Axis sign                     | `0x02`               |
| Register (heading/roll/pitch) | `0x1A` (6 bytes)     |

Raw 16-bit Euler values (LSB = 1/16°) are converted to radians and packed into a quaternion via `tf2::Quaternion::setRPY`.

---

### 4.4 `bno08x_driver`

**Package**: `bno08x_ros2_driver`
**Language**: C++ (uses Hillcrest SH-2 library)

An alternative, higher-performance driver supporting the BNO085/BNO086 family over I2C (UART/SPI planned). Provides full IMU output including magnetometer.

#### Publications

| Topic               | Type                          | Rate         |
| ------------------- | ----------------------------- | ------------ |
| `/imu/data`       | `sensor_msgs/Imu`           | Up to 400 Hz |
| `/magnetic_field` | `sensor_msgs/MagneticField` | 100 Hz       |

#### Default Configuration (`config/bno085_i2c.yaml`)

| Parameter                       | Value            |
| ------------------------------- | ---------------- |
| `frame_id`                    | `"bno085"`     |
| `i2c.device`                  | `"/dev/i2c-7"` |
| `i2c.address`                 | `"0x4A"`       |
| `publish.imu.rate`            | 100 Hz           |
| `publish.magnetic_field.rate` | 100 Hz           |

---

### 4.5 `e_stop_relay`

**Package**: `drivers`
**Source**: `src/e_stop_relay.cpp`
**Language**: C++

Safety gateway between navigation and the motors. When the e-stop is engaged, all velocity commands are blocked and replaced with zero-twist at 10 Hz, and active Nav2 goals are cancelled.

#### Subscriptions

| Topic           | Type                    | Description                        |
| --------------- | ----------------------- | ---------------------------------- |
| `/cmd_vel_in` | `geometry_msgs/Twist` | Input velocity from Nav2 or teleop |

#### Publications

| Topic        | Type                    | Description                      |
| ------------ | ----------------------- | -------------------------------- |
| `/cmd_vel` | `geometry_msgs/Twist` | Gated output to `motor_driver` |

#### Services

| Name        | Type                 | Description                            |
| ----------- | -------------------- | -------------------------------------- |
| `/e_stop` | `std_srvs/SetBool` | `true` = engage, `false` = release |

When engaged, the node also sends cancel actions to:

- `/navigate_to_pose` (Nav2)
- `/navigate_through_poses` (Nav2)

---

### 4.6 `pose_relay`

**Package**: `drivers`
**Source**: `scripts/pose_relay_node.py`
**Language**: Python

Re-publishes the SLAM pose at 2 Hz with `TRANSIENT_LOCAL` durability so that late-joining nodes (e.g., the domain bridge) receive the last known pose immediately on subscription.

#### Subscriptions

| Topic     | Type                                        | Description         |
| --------- | ------------------------------------------- | ------------------- |
| `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | SLAM Toolbox output |

#### Publications

| Topic                   | Type                                        | QoS             | Description                 |
| ----------------------- | ------------------------------------------- | --------------- | --------------------------- |
| `/charge_mapper/pose` | `geometry_msgs/PoseWithCovarianceStamped` | TRANSIENT_LOCAL | Relayed mapper pose at 2 Hz |

---

### 4.7 `exploration_manager`

**Package**: `Exploration-samsam`
**Source**: `src/exploration_manager.cpp`
**Language**: C++

Frontier-based autonomous explorer. Continuously analyses the occupancy grid for unexplored boundaries, clusters them, selects the best goal, and drives Nav2 to visit it. Includes retreat and in-place scanning behaviours.

#### Subscriptions

| Topic    | Type                       | Description              |
| -------- | -------------------------- | ------------------------ |
| `/map` | `nav_msgs/OccupancyGrid` | Live SLAM occupancy grid |

#### Services (server)

| Name                    | Type                 | Description                        |
| ----------------------- | -------------------- | ---------------------------------- |
| `/toggle_exploration` | `std_srvs/SetBool` | `true` = start, `false` = stop |

#### Actions (client)

| Name                  | Type                         | Description                     |
| --------------------- | ---------------------------- | ------------------------------- |
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | Sends exploration goals to Nav2 |

#### Parameters

| Parameter                      | Default                | Description                                           |
| ------------------------------ | ---------------------- | ----------------------------------------------------- |
| `map_topic`                  | `"map"`              | Occupancy grid topic                                  |
| `nav_action_name`            | `"navigate_to_pose"` | Nav2 action name                                      |
| `loop_period_ms`             | `1500`               | Main loop period (ms)                                 |
| `min_frontier_distance_m`    | `0.6`                | Minimum distance to a frontier cluster to consider it |
| `obstacle_clearance_m`       | `0.25`               | Required clear radius around goal                     |
| `blacklist_radius_m`         | `0.40`               | Radius around a failed goal to avoid                  |
| `goal_timeout_sec`           | `45.0`               | Cancel goal if not reached within this time           |
| `min_cluster_size`           | `8`                  | Minimum cells for a valid frontier cluster            |
| `retreat_distance_m`         | `0.35`               | How far to retreat when trapped                       |
| `retreat_trigger_distance_m` | `0.20`               | Obstacle distance that triggers retreat               |
| `frontier_standoff_m`        | `0.30`               | Approach goal placed this far short of frontier       |
| `scan_yaw_step_rad`          | `0.7`                | Rotation step during in-place scan                    |
| `scan_hold_sec`              | `1.0`                | Pause between scan rotations                          |

#### Exploration Pipeline

```
1. Subscribe /map
2. Detect frontier cells (free cell adjacent to unknown cell)
3. Cluster frontiers via BFS flood-fill
4. Filter clusters: size ≥ min_cluster_size, not blacklisted
5. Score clusters: score = distance - 0.2 × cluster_size  (lower = better)
6. Place standoff goal 0.30 m short of best cluster centroid
7. Validate goal: obstacle clearance ≥ 0.25 m
8. Send goal to /navigate_to_pose
9. On arrival: perform in-place scan (0.7 rad steps, 1 s hold each)
10. On failure/timeout: blacklist goal location (max 50 entries), retry
11. Retreat if obstacle within 0.20 m: back up 0.35 m, then resume
```

---

### 4.8 `patrol_follower`

**Package**: `patrol_follower`
**Source**: `patrol_follower/follower_node.py`
**Language**: Python

Makes the patrol robot autonomously track the mapper robot by periodically sending Nav2 goals to the mapper's last known position.

#### Subscriptions

| Topic                   | Type                                        | QoS         | Description |
| ----------------------- | ------------------------------------------- | ----------- | ----------- |
| `/charge_mapper/pose` | `geometry_msgs/PoseWithCovarianceStamped` | Best-effort | Mapper pose |

#### Actions (client)

| Name                  | Type                         | Description               |
| --------------------- | ---------------------------- | ------------------------- |
| `/navigate_to_pose` | `nav2_msgs/NavigateToPose` | Sends follow goal to Nav2 |

#### Parameters

| Parameter               | Default                   | Description                            |
| ----------------------- | ------------------------- | -------------------------------------- |
| `mapper_odom_topic`   | `"/charge_mapper/pose"` | Mapper pose topic                      |
| `min_follow_distance` | `0.5` m                 | Minimum displacement before new goal   |
| `min_follow_yaw`      | `0.5` rad               | Minimum heading change before new goal |
| `map_frame`           | `"map"`                 | Planning frame                         |
| `check_interval`      | `2.0` s                 | How often to evaluate a new goal       |

A new goal is sent only when the mapper has moved ≥ 0.5 m **or** rotated ≥ 0.5 rad since the last goal, preventing redundant navigation commands. The previous goal is cancelled before issuing a new one.

---

### 4.9 `robot_handler`

**Package**: `robot_handler`
**Source**: `robot_handler/robot_handler.py`
**Language**: Python

Remote command dispatcher. Subscribes to a JSON command topic and orchestrates subsystem start/stop and e-stop control. Filters commands by `robot_id` so the same topic can address multiple robots.

#### Subscriptions

| Topic               | Type                | Description          |
| ------------------- | ------------------- | -------------------- |
| `/robot_commands` | `std_msgs/String` | JSON command payload |

#### Services (client)

| Name        | Type                 | Description            |
| ----------- | -------------------- | ---------------------- |
| `/e_stop` | `std_srvs/SetBool` | Emergency stop control |

#### Command JSON Schema

```json
{
  "robot_id": "charge_patrol",
  "action": "<action_name>"
}
```

| Action                   | Effect                                            |
| ------------------------ | ------------------------------------------------- |
| `start_camera`         | Launch camera + fire detector subprocess          |
| `stop_camera`          | Kill camera + fire detector subprocess            |
| `start_exploration`    | Call `/toggle_exploration true` via subprocess  |
| `stop_exploration`     | Call `/toggle_exploration false` via subprocess |
| `start_robot_follower` | Launch patrol follower subprocess                 |
| `stop_robot_follower`  | Kill patrol follower subprocess                   |
| `emergency_stop`       | Call `/e_stop true`, stop exploration           |
| `reset_emergency_stop` | Call `/e_stop false`                            |

Subprocesses are launched with `os.setsid()` for session isolation. Shutdown uses SIGTERM with a SIGKILL fallback.

---

### 4.10 `fire_detector_node`

**Package**: `ros-fire-detection`
**Source**: `fire_detector/fire_detector_node.py`
**Language**: Python (requires virtual environment with Ultralytics YOLO + PyTorch)

Runs YOLOv8 inference on the compressed camera stream to detect fire. Processes every 10th frame to manage compute load.

#### Subscriptions

| Topic                 | Type                            | Description        |
| --------------------- | ------------------------------- | ------------------ |
| `/image/compressed` | `sensor_msgs/CompressedImage` | JPEG camera stream |

#### Publications

| Topic                | Type                | Description            |
| -------------------- | ------------------- | ---------------------- |
| `/yolo/detections` | `std_msgs/String` | JSON detection results |

#### Detection Output Schema

```json
{
  "timestamp": 1712345678.123,
  "frame_width": 640,
  "frame_height": 480,
  "detections": [
    {
      "class": "fire",
      "confidence": 0.87,
      "bbox": [x1, y1, x2, y2]
    }
  ]
}
```

#### Key Parameters (hardcoded)

| Parameter            | Value                       |
| -------------------- | --------------------------- |
| Model path           | `models/v1/best.pt`       |
| Confidence threshold | 0.2                         |
| Frame skip           | 10 (process 1 in 10)        |
| Inference resolution | 320 px                      |
| Device               | CUDA if available, else CPU |

A summary (detection count, FPS) is logged to console every 5 seconds.

---

## 5. Topics, Services & Actions Reference

### Topics

| Topic                   | Type                          | Publisher                           | Subscriber(s)                      | Description          |
| ----------------------- | ----------------------------- | ----------------------------------- | ---------------------------------- | -------------------- |
| `/cmd_vel_in`         | `Twist`                     | Nav2 / teleop                       | `e_stop_relay`                   | Velocity input       |
| `/cmd_vel`            | `Twist`                     | `e_stop_relay`                    | `motor_driver`                   | Gated motor command  |
| `/wheel/odom`         | `Odometry`                  | `odom_driver`                     | EKF, slam_toolbox                  | Encoder odometry     |
| `/imu/data`           | `Imu`                       | `bno055_node` / `bno08x_driver` | EKF                                | IMU orientation      |
| `/odometry/filtered`  | `Odometry`                  | EKF                                 | slam_toolbox, Nav2                 | Fused odometry       |
| `/scan`               | `LaserScan`                 | RPLiDAR driver                      | slam_toolbox, Nav2                 | 2-D LiDAR scan       |
| `/map`                | `OccupancyGrid`             | slam_toolbox                        | `exploration_manager`, AMCL      | Live map             |
| `/pose`               | `PoseWithCovarianceStamped` | slam_toolbox                        | `pose_relay`                     | Raw SLAM pose        |
| `/charge_mapper/pose` | `PoseWithCovarianceStamped` | `pose_relay`                      | `patrol_follower`, domain_bridge | Relayed mapper pose  |
| `/robot_commands`     | `String`                    | Remote operator / UI                | `robot_handler`                  | JSON commands        |
| `/image/compressed`   | `CompressedImage`           | Camera driver                       | `fire_detector_node`             | JPEG camera frames   |
| `/yolo/detections`    | `String`                    | `fire_detector_node`              | UI / logging                       | JSON fire detections |
| `/tf`                 | TF                            | Multiple                            | All nodes                          | Transform tree       |

### Services

| Service                 | Type                 | Server                  | Description                     |
| ----------------------- | -------------------- | ----------------------- | ------------------------------- |
| `/e_stop`             | `std_srvs/SetBool` | `e_stop_relay`        | Engage / release emergency stop |
| `/toggle_exploration` | `std_srvs/SetBool` | `exploration_manager` | Start / stop exploration        |

### Actions

| Action                      | Type                               | Server | Client(s)                                                      | Description                |
| --------------------------- | ---------------------------------- | ------ | -------------------------------------------------------------- | -------------------------- |
| `/navigate_to_pose`       | `nav2_msgs/NavigateToPose`       | Nav2   | `exploration_manager`, `patrol_follower`, `e_stop_relay` | Navigate to a pose goal    |
| `/navigate_through_poses` | `nav2_msgs/NavigateThroughPoses` | Nav2   | `e_stop_relay`                                               | Navigate through waypoints |

---

## 6. Launch Files

### `hardware_bringup.launch.py`

Brings up all hardware drivers and localisation.

Starts:

- `robot_state_publisher` (URDF from `urdf/robot.urdf`)
- Static TF: `base_link → laser` (z = +0.15 m)
- Static TF: `base_link → imu_link` (z = +0.06 m)
- RPLiDAR driver
- `e_stop_relay`
- `motor_driver`
- `odom_driver`
- `bno08x_driver` (with `config/bno085_i2c.yaml`)
- `robot_localization` EKF (with `params/ekf.yaml`)

### `robot_bringup.launch.py`

Top-level meta-launcher for a complete robot bringup.

Arguments:

| Argument     | Default             | Description           |
| ------------ | ------------------- | --------------------- |
| `robot_id` | `"charge_patrol"` | Robot identity string |

Includes: `hardware_bringup`, `nav2`, `domain_bridge`, `robot_handler`, `exploration_manager`.

### `nav2.launch.py`

Detects hostname at runtime:

- **`charge_mapper`**: Runs `nav2_bringup` with SLAM enabled.
- **Other (patrol)**: Runs Nav2 navigation only + AMCL localisation using map from the domain bridge.

### `slam.launch.py`

Starts `slam_toolbox` in async mode.

Key subscriptions: `/scan`, `/odometry/filtered`
Key publications: `/map`, `/pose`

### `follower.launch.py`

Starts `patrol_follower` with fixed parameters (`min_follow_distance = 0.5 m`, `min_follow_yaw = 0.5 rad`).

### `fire_detector.launch.py`

Starts camera publisher and `fire_detector_node`. The fire detector is launched using the virtual-environment Python interpreter at `/home/ubuntu/colcon/ros2_venv/bin/python3`.

### `domain_bridge.launch.py`

Bridges the ROS2 domain between mapper and patrol robots. Exports `/map`, `/charge_mapper/pose`, and `/scan` from the mapper domain.

### `bno085_i2c.launch.py`

Starts `bno08x_driver` with `config/bno085_i2c.yaml`.

---

## 7. User Interface

A React.js web dashboard connects to the robot stack via `rosbridge_websocket`.

**Location**: `User-Interface-foxglove-branch/`

### Architecture

```
Browser (React) ──WebSocket──▶ rosbridge_websocket (:9090) ──▶ ROS2
                              rosapi_node (topic/node discovery)
```

### Key Components

| Component                 | Subscribes           | Description                           |
| ------------------------- | -------------------- | ------------------------------------- |
| `GlobalMap.jsx`         | `/pose`            | Renders robot position on a world map |
| `RobotControlPanel.jsx` | —                   | Sends commands to `/robot_commands` |
| `RobotSelector.jsx`     | —                   | Selects target robot by ID            |
| `AlertPanel.jsx`        | `/yolo/detections` | Displays fire alerts                  |
| `ChatterLog.jsx`        | Multiple             | Live ROS2 message feed                |

### Startup

The UI launches automatically from a desktop shortcut. No terminal commands are needed to start it.

---

## 8. Configuration & Tuning

### EKF (`params/ekf.yaml`)

The `robot_localization` EKF fuses `/wheel/odom` and `/imu/data`. Key settings:

- **Inputs**: `odom0 = /wheel/odom`, `imu0 = /imu/data`
- **Output**: `/odometry/filtered`
- **`odom_driver` should have `publish_tf = false`** — the EKF owns the `odom → base_link` transform.

### Exploration Tuning

If the robot gets stuck or misses frontiers, adjust in the launch or parameter file:

| Symptom                              | Parameter to adjust                  |
| ------------------------------------ | ------------------------------------ |
| Robot attempts unreachable frontiers | Increase `obstacle_clearance_m`    |
| Exploration is too conservative      | Decrease `min_frontier_distance_m` |
| Robot keeps retrying the same spot   | Increase `blacklist_radius_m`      |
| Goals time out too quickly           | Increase `goal_timeout_sec`        |
| Robot doesn't scan after arrival     | Decrease `scan_yaw_step_rad`       |

### Fire Detection Tuning

| Symptom                  | Parameter to adjust                            |
| ------------------------ | ---------------------------------------------- |
| Too many false positives | Increase `conf` (default 0.2)                |
| Inference too slow       | Reduce `img_size` or increase `frame_skip` |
| Detections laggy         | Decrease `frame_skip`                        |

---

## 9. Operation

### Boot Behaviour

Both robots start their full software stack automatically on power-up via a systemd service file. No manual commands are required.

| Robot             | What starts automatically                                                                                        |
| ----------------- | ---------------------------------------------------------------------------------------------------------------- |
| `charge_mapper` | Hardware drivers, SLAM Toolbox, Nav2 (with SLAM), domain bridge, pose relay                                      |
| `charge_patrol` | Hardware drivers, AMCL, Nav2 (navigation only), domain bridge, exploration manager, robot handler, fire detector |

Once powered on and booted, both robots are fully operational and ready to receive commands.

### User Workflow

The operator's only interactions are the following. Everything else runs automatically.

#### 1. Open the Dashboard

Double-click the CHARGE UI shortcut on the desktop. The web dashboard opens in the browser and connects to both robots via rosbridge.

#### 2. Mapper Robot

Use the dashboard to issue any of the following commands:

| Action                       | Dashboard Command        | Effect                                 |
| ---------------------------- | ------------------------ | -------------------------------------- |
| Drive manually               | Keyboard teleop          | Direct motor control via e-stop relay  |
| Send a Nav2 goal             | Nav2 Goal tool           | Navigate to a specific pose            |
| Start autonomous exploration | `start_exploration`    | Frontier-based exploration begins      |
| Stop autonomous exploration  | `stop_exploration`     | Exploration halts                      |
| Emergency stop               | `emergency_stop`       | All motion stops, Nav2 goals cancelled |
| Release emergency stop       | `reset_emergency_stop` | Normal operation resumes               |

The mapper builds and broadcasts the map continuously as it moves.

#### 3. Patrol Robot

Use the dashboard to issue any of the following commands:

| Action                       | Dashboard Command        | Effect                                 |
| ---------------------------- | ------------------------ | -------------------------------------- |
| Drive manually               | Keyboard teleop          | Direct motor control via e-stop relay  |
| Send a Nav2 goal             | Nav2 Goal tool           | Navigate to a specific pose            |
| Start following mapper       | `start_robot_follower` | Patrol tracks the mapper's position    |
| Stop following mapper        | `stop_robot_follower`  | Follower stops                         |
| Start fire detection         | `start_camera`         | Camera + YOLO pipeline activates       |
| Stop fire detection          | `stop_camera`          | Camera pipeline stops                  |
| Emergency stop               | `emergency_stop`       | All motion stops, Nav2 goals cancelled |
| Release emergency stop       | `reset_emergency_stop` | Normal operation resumes               |

### Diagnostic Commands (SSH)

If needed for debugging, run on either robot over SSH:

```bash
# Confirm all nodes are running
ros2 node list

# Monitor fused odometry
ros2 topic echo /odometry/filtered

# Inspect the TF tree
ros2 run tf2_tools view_frames

# Watch fire detections live
ros2 topic echo /yolo/detections

# Manually engage / release e-stop
ros2 service call /e_stop std_srvs/srv/SetBool "{data: true}"
ros2 service call /e_stop std_srvs/srv/SetBool "{data: false}"
```
