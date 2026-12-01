# Nodding LiDAR — 2D-to-3D SLAM Reconstruction (RTAB-Map)

This project turns a cheap 2D RPLiDAR into a 3D scanning sensor by mounting it on a servo that nods it up and down. As the LiDAR nods, each 2D scan line sweeps through a different vertical angle, and over one full nod cycle the accumulated scan lines build up a full 3D point cloud. That 3D cloud is fed into RTAB-Map (or KISS-ICP) for odometry and SLAM, producing a 3D reconstructed map of the environment.

## Contents

- [How It Works](#how-it-works-high-level)
- [Hardware](#hardware)
- [Software Prerequisites](#software-prerequisites)
- [Repository Layout](#repository-layout)
- [Clone Vendored Dependencies](#clone-vendored-dependencies)
- [Minimal URDF Requirement](#minimal-urdf-requirement)
- [Step 1 — Flash the Arduino Nano](#step-1--flash-the-arduino-nano)
- [Step 2 — Build the ROS2 Workspace](#step-2--build-the-ros2-workspace)
- [Step 3 — Identify Serial Ports](#step-3--identify-serial-ports)
- [Step 4 — Run the Pipeline](#step-4--run-the-pipeline)
- [Tuning Notes](#tuning-notes)
- [Troubleshooting](#troubleshooting)

## How It Works (High Level)

1. **Arduino Nano + Servo** drive the LiDAR tilt in a triangle wave (smooth up-down nodding motion). The Arduino also reads a potentiometer/feedback pin on the servo to measure the *actual* angle (servos drift from their commanded angle under load), filters it, and streams `timestamp,angle` pairs over serial.
2. **`arduino_bridge` (ROS2 node)** reads that serial stream and republishes it as a `sensor_msgs/JointState` on `/joint_states`, with angle correction (`servo_stretch_factor`) to compensate for mechanical squashing of the point cloud.
3. **`robot_state_publisher`** uses the URDF (which defines `servo_tilt_joint` linking `base_link` → `laser_link`) plus `/joint_states` to publish a live TF transform of the LiDAR's tilt angle. This is what lets every 2D scan ray be correctly placed in 3D space based on the nod angle at that exact timestamp.
4. **`sllidar_node`** publishes raw 2D `/scan` data from the RPLiDAR.
5. **`laserscan_to_pointcloud_node`** converts each 2D `/scan` into a 3D point cloud (`/cloud_3d`), using the live TF tree so each point already carries correct tilt info.
6. **`point_cloud_assembler`** accumulates many of these 3D slices (one per `assembling_time` window, here 1.0s — i.e. roughly one nod cycle) into a single dense `/assembled_cloud`.
7. **Odometry** (`rtabmap_odom icp_odometry` or `kiss_icp`) estimates how the sensor rig moves through space, scan-to-scan, using ICP on the assembled clouds.
8. **`rtabmap_slam`** takes the odometry + assembled clouds and builds the full 3D map, handling loop closure and drift correction.

In short: **servo nod → known tilt angle via TF → 2D scan becomes 3D points → assemble into dense clouds → ICP odometry → RTAB-Map SLAM.**

```mermaid
flowchart TD
    A["Arduino Nano + Servo<br/>triangle-wave nod, reads feedback<br/>potentiometer, streams timestamp,angle"] -->|serial| B["arduino_bridge (ROS2 node)<br/>applies servo_stretch_factor"]
    B -->|"/joint_states"| C["robot_state_publisher<br/>+ URDF (servo_tilt_joint:<br/>base_link → laser_link)"]
    C -->|"live TF"| E
    D["sllidar_node<br/>RPLiDAR driver"] -->|"/scan (2D)"| E["laserscan_to_pointcloud_node<br/>2D scan → 3D points using TF"]
    E -->|"/cloud_3d"| F["point_cloud_assembler<br/>accumulates one nod cycle<br/>(assembling_time)"]
    F -->|"/assembled_cloud"| G["Odometry<br/>rtabmap_odom icp_odometry<br/>or kiss_icp"]
    F -->|"/assembled_cloud"| H["rtabmap_slam<br/>loop closure + drift correction"]
    G --> H
    H --> I["3D reconstructed map"]
```

## Hardware

- RPLiDAR (A1/A2/A3-class), connected directly to the PC via USB (`/dev/ttyUSB0`)
- Arduino Nano, connected to the PC via USB (`/dev/ttyUSB1`)
- A hobby servo (e.g. SG90/MG90 class) physically mounted to nod the LiDAR up/down
- The servo's analog feedback wire (potentiometer tap) connected to Arduino pin `A0` (for closed-loop angle sensing — only works with feedback-capable/modified servos)
- Servo signal wire connected to Arduino pin `D9`

## Software Prerequisites

- Ubuntu + ROS2 (Humble or later recommended)
- `sllidar_ros2` package (RPLiDAR driver)
- `rtabmap_ros` (provides `rtabmap_slam`, `rtabmap_odom`, `rtabmap_util`)
- `pointcloud_to_laserscan` package
- `kiss_icp` ROS2 package (optional alternative odometry source)
- `robot_state_publisher`
- Arduino IDE (or `arduino-cli`) to flash the Nano
- Python serial library: `pip install pyserial`

## Repository Layout

```
~/nodding_lidar/src/
├── kiss-icp/            # KISS-ICP ROS2 package (alternative odometry)
├── nodding_scanner/     # Custom package: arduino_bridge node + URDF
└── sllidar_ros2/        # RPLiDAR ROS2 driver
```

Inside `nodding_scanner` you need:

- `nodding_scanner/arduino_bridge.py` — the bridge node (see Step 1 below for the matching Arduino sketch)
- `urdf/nodding_lidar.urdf` — defines `base_link`, `servo_tilt_joint`, `laser_link`

`kiss-icp/` and `sllidar_ros2/` are **not** part of this repo — they are vendored third-party ROS2 packages (each with their own upstream git history) and are excluded via `.gitignore`. Only `nodding_scanner/` is original work tracked here. Clone the other two into `src/` yourself before building — see "Clone Vendored Dependencies" below.

### Clone Vendored Dependencies

Before running `colcon build`, clone these two packages into `src/` (they are git-ignored in this repo, so they won't already be there after cloning):

```bash
cd ~/nodding_lidar/src
git clone https://github.com/PRBonn/kiss-icp.git kiss-icp
git clone https://github.com/Slamtec/sllidar_ros2.git sllidar_ros2
cd ~/nodding_lidar
```

### Minimal URDF Requirement

The URDF must define a revolute (or continuous) joint named **`servo_tilt_joint`** connecting `base_link` to `laser_link` (the LiDAR's TF frame, matching `frame_id:=laser_link` used by `sllidar_node`). The joint's rotation axis must match the physical nodding axis of your servo mount. `robot_state_publisher` + `arduino_bridge`'s `/joint_states` together drive this joint's live transform.

## Step 1 — Flash the Arduino Nano

Upload `nodding_lidar_servo.ino` (in this repo) to the Nano. Each loop it:

- Computes a target tilt angle from a triangle wave (`midPoint`, `amplitude`, `frequency`)
- Commands the servo to that angle
- Reads the feedback potentiometer and low-pass filters it into `filteredFeedback` (the true measured angle, since servos drift from their commanded position under load)
- Prints `<micros>,<filteredFeedback>` over serial at 115200 baud, ~50Hz (20ms loop delay) — this raw CSV format is what `arduino_bridge.py` expects (`parts[0]` = micros timestamp, `parts[1]` = angle in degrees). It reports the *filtered feedback* angle, not the commanded target, since that's the true sensor pose used for reconstruction.
- Non-blockingly listens for a `"S,frequency,amplitude,midpoint\n"` configuration line on serial (sent once by `arduino_bridge` on startup, built from its `frequency`/`amplitude`/`midpoint` ROS2 parameters) and applies it to live-update the triangle wave — so the ROS-side parameters now actually control the physical nod motion, not just the timestamp math.

Calibrate `minAnalog`/`maxAnalog` in the sketch to your specific servo's feedback range (read raw `analogRead(A0)` values at both physical end-stops).

## Step 2 — Build the ROS2 Workspace

Make sure you've cloned `kiss-icp` and `sllidar_ros2` into `src/` first (see "Clone Vendored Dependencies" above) — they are not included in this repo.

```bash
cd ~/nodding_lidar
colcon build --symlink-install
source install/setup.bash
```

## Step 3 — Identify Serial Ports

```bash
ls /dev/ttyUSB*
```

Typically the RPLiDAR enumerates as `/dev/ttyUSB0` and the Arduino as `/dev/ttyUSB1`. Confirm with `dmesg | tail` after plugging each in one at a time. Adjust permissions if needed: `sudo usermod -aG dialout $USER` (then re-login).

## Step 4 — Run the Pipeline

Open one terminal per step below, sourcing the workspace (`source install/setup.bash`) in each first.

```mermaid
flowchart LR
    T1["Terminal 1<br/>arduino_bridge"] --> T2["Terminal 2<br/>sllidar_node"]
    T2 --> T3["Terminal 3<br/>robot_state_publisher"]
    T3 --> T4["Terminal 4<br/>point_cloud_assembler"]
    T4 --> T5["Terminal 5<br/>laserscan_to_pointcloud_node"]
    T5 --> T6["Terminals 6 & 7<br/>Odometry + rtabmap_slam"]
```

**Terminal 1 — Arduino bridge (publishes nod angle as `/joint_states`)**

```bash
cd ~/nodding_lidar
ros2 run nodding_scanner arduino_bridge
```

**Terminal 2 — LiDAR driver (publishes raw 2D `/scan`)**

```bash
ros2 run sllidar_ros2 sllidar_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p serial_baudrate:=115200 \
  -p frame_id:=laser_link
```

**Terminal 3 — Robot state publisher (publishes TF from URDF + joint states)**

```bash
cd ~/nodding_lidar
ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(cat src/nodding_scanner/urdf/nodding_lidar.urdf)"
```

**Terminal 4 — Point cloud assembler (accumulates 3D slices into dense clouds)**

```bash
ros2 run rtabmap_util point_cloud_assembler --ros-args \
  -r cloud:=/cloud_3d \
  -r assembled_cloud:=/assembled_cloud \
  -p fixed_frame_id:=base_link \
  -p assembling_time:=1.0
```

**Terminal 5 — 2D scan → 3D point cloud converter (uses live TF for tilt angle)**

```bash
ros2 run pointcloud_to_laserscan laserscan_to_pointcloud_node --ros-args \
  -r scan_in:=/scan \
  -r cloud:=/cloud_3d \
  -p target_frame:=base_link
```

**Terminals 6 & 7 — Odometry + SLAM**

Option A — RTAB-Map's own ICP odometry + RTAB-Map SLAM:

```bash
# Terminal 6
ros2 run rtabmap_odom icp_odometry \
  --Odom/GuessMotion true \
  --Icp/Strategy 0 \
  --Icp/PointToPlane false \
  --ros-args \
  -p frame_id:=base_link \
  -p subscribe_scan:=false \
  -p subscribe_scan_cloud:=true \
  -p approx_sync:=true \
  -r scan_cloud:=/assembled_cloud \
  -r scan:=/fake_scan

# Terminal 7
ros2 run rtabmap_slam rtabmap \
  --delete_db_on_start \
  --Reg/Strategy 1 \
  --Icp/Strategy 0 \
  --Icp/PointToPlane false \
  --RGBD/NeighborLinkRefining true \
  --Kp/MaxFeatures -1 \
  --Grid/3D true \
  --ros-args \
  -p frame_id:=base_link \
  -p subscribe_depth:=false \
  -p subscribe_rgb:=false \
  -p subscribe_scan:=false \
  -p subscribe_scan_cloud:=true \
  -p approx_sync:=true \
  -r scan_cloud:=/assembled_cloud \
  -r scan:=/fake_scan
```

Option B — Replace Terminal 6 with KISS-ICP for odometry (still need Terminal 7's `rtabmap_slam` command to actually build the map/loop-close, subscribing to KISS-ICP's odometry output instead):

```bash
ros2 launch kiss_icp odometry.launch.py \
  topic:=/assembled_cloud \
  frame:=base_link
```

Once all terminals are running and the rig is moved around the space (while the servo nods continuously), RTAB-Map builds the 3D map in real time. Use `rtabmap-databaseViewer` or RViz2 (subscribe to `/rtabmap/cloud_map` or `/assembled_cloud`) to visualize progress.

## Tuning Notes

- **`assembling_time` (Terminal 4):** should roughly match one full nod period (`1 / frequency` from the Arduino sketch) so each assembled cloud covers a complete vertical sweep without excessive motion blur. With `frequency = 0.1` Hz that's a 10s period — the value `1.0` in the example commands is a starting point and likely needs increasing to match your actual nod speed.
- **`servo_stretch_factor` (arduino_bridge param):** if the reconstructed 3D geometry looks vertically squashed/flat, increase this value; if it looks stretched/exaggerated, decrease it. Calibrate by scanning a known flat wall and adjusting until it appears flat.
- **`frequency`/`amplitude`/`midpoint` params on `arduino_bridge`:** these must match the real physical motion (currently set on the Arduino sketch itself, see the Step 1 note above) — mismatches will cause incorrect timestamp-to-angle interpolation.
- **Feedback potentiometer calibration (`minAnalog`/`maxAnalog`):** wrong values will shift/scale the filtered feedback angle reported over serial, which directly biases every 3D point's tilt placement.

## Troubleshooting

- **No `/joint_states` data / TF errors:** check `serial_port` param on `arduino_bridge` matches the Arduino's actual port, and that nothing else (e.g. Arduino IDE Serial Monitor) is holding the port open.
- **Flat / empty point cloud:** verify TF tree is complete (`ros2 run tf2_tools view_frames`) — you need a continuous chain from `base_link` to `laser_link` driven by the URDF + joint states.
- **Odometry jumps/fails:** ensure the rig is moved slowly and smoothly; ICP odometry on sparse nodding-LiDAR clouds is sensitive to large motion between assembled clouds.
- **Squashed/distorted 3D shapes:** recalibrate `servo_stretch_factor` and confirm the Arduino feedback potentiometer is correctly wired and calibrated.
