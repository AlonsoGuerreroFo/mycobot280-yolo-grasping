# myCobot 280 Grasping System

Autonomous object grasping pipeline for the **myCobot 280 M5** robotic arm using ROS2 Jazzy, MoveIt2, YOLO open-vocabulary detection, and a LIDAR-guided Behavior Tree.

The system detects objects on a conveyor belt, stops the belt, computes a 3-D grasp pose, executes the grasp motion, verifies success with LIDAR, and deposits the object in a drop zone — all autonomously.

---

## Hardware Requirements

| Component | Model | Role |
|---|---|---|
| Robot arm | myCobot 280 M5 | 6-DOF manipulator |
| Compute (robot side) | NVIDIA Jetson | Runs `arm_server.py` — controls the arm directly via USB |
| Compute (main PC) | Ubuntu 24.04 x86 | Runs ROS2, MoveIt, YOLO, BT |
| Depth camera | Orbbec Astra Pro | RGB-D — object detection + 3-D pose |
| LIDAR | SLAMTEC RPLIDAR S3 | Grasp verification and position refinement |

> **Network:** The Jetson and the main PC must be on the same LAN.
> The Jetson IP defaults to `10.42.0.1:8020` (configurable in `arm_http_bridge.py` and `arm_server.py`).

---

## Software Prerequisites

- **ROS2 Jazzy** on **Ubuntu 24.04** — [Installation guide](https://docs.ros.org/en/jazzy/Installation.html)
- **MoveIt2 for Jazzy** — `sudo apt install ros-jazzy-moveit`
- **Python 3.12+** with: `pip install ultralytics fastapi uvicorn requests pymycobot`
- **scikit-learn** (optional, for grasp correction training): `pip install scikit-learn`
- External ROS2 packages — build from source before this repo:
  - [`sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2)
  - [`ros2_astra_camera`](https://github.com/orbbec/ros2_astra_camera)
  - [`usb_cam`](https://github.com/ros-drivers/usb_cam)

---

## Repository Structure

```
.
├── src/
│   ├── mycobot_bt/              ← Main package: Behavior Tree, behaviors, conveyor controller
│   ├── mycobot_pose_action/     ← C++ action servers: SetPose and SetJoints (wrap MoveIt)
│   ├── stereo_yolo/             ← YOLO node, depth fusion, ROI filter, camera watchdog
│   ├── mycobot_moveit_config/   ← MoveIt config for myCobot 280 (based on automaticaddison*)
│   ├── mycobot_system_tests/    ← arm_http_bridge.py: ROS2 → Jetson HTTP bridge (based on automaticaddison*)
│   └── mycobot_description/     ← URDF and meshes for myCobot 280 (automaticaddison*, unmodified)
├── jetson/
│   └── arm_server.py            ← Standalone HTTP server — runs ON the Jetson, not on the PC
├── docs/
│   ├── architecture.md          ← Node graph and data flow
│   └── hardware.md              ← Wiring, mounting, calibration notes
├── NOTICE.md                    ← Third-party licenses and attribution
└── LICENSE                      ← MIT (original code); BSD-3-Clause portions noted in NOTICE.md
```

> `*` Packages marked as "based on automaticaddison" were derived from
> [automaticaddison/mycobot_ros2](https://github.com/automaticaddison/mycobot_ros2)
> and are licensed under BSD-3-Clause. See [NOTICE.md](NOTICE.md) for the full license text
> and a summary of what was changed.

---

## Installation

### 1. Set up workspaces

Create three separate ROS2 workspaces and clone their dependencies:

```bash
# External dependency workspaces (build once)
mkdir -p ~/ros2WS/lidar_ws/src && cd ~/ros2WS/lidar_ws/src
git clone https://github.com/Slamtec/sllidar_ros2.git
cd ~/ros2WS/lidar_ws && colcon build && cd ~

# astra_camera and usb_cam — follow their own READMEs

# Main workspace for this repo
mkdir -p ~/ros2WS/myCobot_280-M5/src
mkdir -p ~/ros2WS/YOLO/src
mkdir -p ~/ros2WS/mycobot_grasping/src
```

### 2. Clone this repository

```bash
git clone https://github.com/<your-username>/mycobot-grasping.git
```

Copy (or symlink) the packages to the correct workspaces:

```bash
# myCobot_280-M5 workspace (MoveIt + description + bridge)
cp -r mycobot-grasping/src/mycobot_moveit_config  ~/ros2WS/myCobot_280-M5/src/
cp -r mycobot-grasping/src/mycobot_system_tests   ~/ros2WS/myCobot_280-M5/src/
cp -r mycobot-grasping/src/mycobot_description    ~/ros2WS/myCobot_280-M5/src/

# YOLO workspace
cp -r mycobot-grasping/src/stereo_yolo            ~/ros2WS/YOLO/src/

# Grasping workspace (BT + action servers)
cp -r mycobot-grasping/src/mycobot_bt             ~/ros2WS/mycobot_grasping/src/
cp -r mycobot-grasping/src/mycobot_pose_action    ~/ros2WS/mycobot_grasping/src/
```

### 3. Build each workspace in order

```bash
cd ~/ros2WS/myCobot_280-M5
colcon build --symlink-install

cd ~/ros2WS/YOLO
colcon build --symlink-install

cd ~/ros2WS/mycobot_grasping
colcon build --symlink-install
```

### 4. Set up the Jetson

Copy `jetson/arm_server.py` to the Jetson and run it there:

```bash
# On the Jetson:
pip install fastapi uvicorn pymycobot
python3 arm_server.py
```

The server listens on port `8020`. Verify it's reachable from the PC:

```bash
curl http://10.42.0.1:8020/api/status
```

---

## YOLO Model

Download the YOLOE model (open-vocabulary) and place it at the expected path:

```bash
mkdir -p ~/robotec_ws
# Download yoloe-11s-seg.pt from https://github.com/ultralytics/assets
# and place it at:  ~/robotec_ws/yoloe-11s-seg.pt
```

---

## Running the System

Source all workspaces in every new terminal before running any command:

```bash
source ~/ros2WS/myCobot_280-M5/install/setup.bash
source ~/ros2WS/YOLO/install/setup.bash
source ~/ros2WS/lidar_ws/install/setup.bash
source ~/ros2WS/mycobot_grasping/install/setup.bash
```

### Launch 1 — Full stack (without BT)

Starts all hardware drivers, MoveIt, YOLO, and the conveyor controller.
Run this first and wait ~20 seconds for everything to initialize.

```bash
ros2 launch mycobot_bt grasping_tree.launch.py \
  use_rviz:=true \
  launch_bt:=false \
  use_http_bridge:=true \
  yolo_model:=yoloe \
  yoloe_vocab:="toy forklift,wooden block,green plastic piece,small pill bottle,toy tractor" \
  target_class:="small pill bottle"
```

| Argument | Default | Description |
|---|---|---|
| `use_rviz` | `true` | Open RViz with MoveIt visualization |
| `launch_bt` | `true` | Launch the Behavior Tree node. Set `false` to run it separately |
| `use_http_bridge` | `true` | Use HTTP bridge to Jetson. `false` = direct serial (same machine) |
| `yolo_model` | `yolo11` | `yoloe` = open-vocabulary; `yolo11` = standard COCO classes |
| `yoloe_vocab` | — | Comma-separated list of classes for YOLOE mode |
| `target_class` | `toy forklift` | Object class the robot will attempt to grasp |

### Launch 2 — Behavior Tree node

In a second terminal (after Launch 1 is fully initialized):

```bash
ros2 run mycobot_bt grasping_tree --ros-args \
  -p target_class:="small pill bottle" \
  -p start_delay_sec:=20.0
```

The BT waits for a trigger on `/bt/start_grasp` (published by `conveyor_stop_controller`
when the target object is detected and the belt has stopped).

#### Change target class at runtime (no restart needed)

```bash
curl -X POST http://localhost:8021/grasp_target \
  -H "Content-Type: application/json" \
  -d '{"target": "wooden block"}'
```

---

## Architecture

```
[Orbbec Astra]──depth──┐
[Astra UVC]────color───┤
                        ├──► stereo_yolo_node ──► /yolo/detections
                        │
[RPLIDAR S3]───/scan───┐│
                        ││
              conveyor_stop_controller
                 (detects target, stops belt)
                        │
                        ▼ /bt/start_grasp
               grasping_tree_node
                        │
            ┌───────────┼───────────┐
            ▼           ▼           ▼
      SelectTarget  LidarRefine  SetPose / SetJoints
      (YOLO pose)  (scan→pose)  (MoveIt action clients)
                                    │
                              set_pose_action_server
                              set_joints_action_server
                                    │
                              move_group (MoveIt2)
                                    │
                              arm_http_bridge ──HTTP──► arm_server (Jetson)
                                                              │
                                                         myCobot 280
```

### ROS2 Topics

| Topic | Type | Publisher | Subscribers |
|---|---|---|---|
| `/yolo/detections` | custom | `stereo_yolo_node` | `YoloDetectFromTopic` (BT) |
| `/scan` | `sensor_msgs/LaserScan` | `sllidar_node` | `LidarRefinePosition`, `VerifyGraspWithLidar` |
| `/arm_controller/joint_trajectory` | `trajectory_msgs/JointTrajectory` | MoveIt | `arm_http_bridge` |
| `/gripper_cmd` | `std_msgs/Int32` | `GripperControl` (BT) | `arm_http_bridge` |
| `/bt/start_grasp` | `std_msgs/Bool` | `conveyor_stop_controller` | `grasping_tree_node` |
| `/bt/done` | `std_msgs/Bool` | `grasping_tree_node` | `conveyor_stop_controller` |
| `/bt/target_class` | `std_msgs/String` | `grasping_tree_node` | `conveyor_stop_controller` |

---

## Calibration

Two transforms need to be adjusted to match your physical setup:

**Camera → base_link** (in `grasping_tree.launch.py`, around line 175):
```python
'--x',     '0.615',   # distance in front of robot (meters)
'--y',     '-0.25',   # lateral offset
'--z',     '0.41',    # height
'--pitch', '0.4887',  # tilt angle (radians)
'--yaw',   '3.1416',  # rotation (π = camera mounted backwards)
```

**LIDAR → base_link** (in `grasping_tree.launch.py`, around line 45):
```python
_LIDAR_TF = dict(x='0.015', y='-0.48', z='0.04', yaw='-1.5708')
```

---

## Grasp Correction Model (optional)

The system includes a simple linear regression model that learns to correct
systematic grasp errors from experience.

After each grasp attempt, measure the observed position error (dx, dy, dz in cm)
and record it. Once you have at least 5 samples, train the model:

```bash
# The BT node's terminal will prompt after each attempt (if run interactively)
# Or trigger training via:
ros2 run mycobot_bt grasping_tree   # then type 'train' at the prompt
```

Samples are saved to `~/ros2WS/mycobot_grasping/grasp_training_data.csv`.
The trained model is saved to `~/ros2WS/mycobot_grasping/grasp_correction_model.pkl`.

---

## Attribution

- Robot description and MoveIt base configuration: [automaticaddison/mycobot_ros2](https://github.com/automaticaddison/mycobot_ros2) (BSD-3-Clause)
- RPLIDAR driver: [Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2)
- Astra camera driver: [orbbec/ros2_astra_camera](https://github.com/orbbec/ros2_astra_camera)
- YOLO models: [Ultralytics](https://github.com/ultralytics/ultralytics)

See [NOTICE.md](NOTICE.md) for full third-party license text.

---

## License

Original code in this repository is licensed under the **MIT License**.
Third-party derived code retains its original **BSD-3-Clause** license.
See [LICENSE](LICENSE) and [NOTICE.md](NOTICE.md) for details.
