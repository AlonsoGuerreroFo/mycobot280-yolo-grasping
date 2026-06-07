# System Architecture

## Node Graph

```
┌─────────────────── PC (Ubuntu 22.04) ─────────────────────────────────────┐
│                                                                              │
│  [Orbbec Astra — depth]  →  astra_camera_node  →  /depth/image_raw         │
│  [Orbbec Astra — color]  →  usb_cam_node       →  /color/image_raw         │
│                                                       │                      │
│                                        stereo_yolo_node                     │
│                                        conveyor_roi_node                    │
│                                        camera_watchdog                      │
│                                               │ /yolo/detections             │
│                                               ▼                              │
│  [RPLIDAR S3]  →  sllidar_node  →  /scan                                   │
│                         │                    │                               │
│                         ▼                    ▼                               │
│                  conveyor_stop_controller ◄──┘                              │
│                    (target detected +                                        │
│                     belt stopped?)                                           │
│                         │ /bt/start_grasp                                   │
│                         ▼                                                    │
│               grasping_tree_node  (Behavior Tree)                           │
│                         │                                                    │
│               ┌─────────┼──────────────────┐                               │
│               │         │                  │                                │
│        SetJoints    SetPose           LidarRefine                          │
│        (action)     (action)          VerifyGrasp                          │
│               │         │                                                   │
│               ▼         ▼                                                   │
│      set_joints_action_server                                               │
│      set_pose_action_server                                                 │
│               │                                                              │
│               ▼                                                              │
│         move_group (MoveIt2)                                                │
│               │  /arm_controller/joint_trajectory                           │
│               ▼                                                              │
│         arm_http_bridge ──────── HTTP POST ──────────────────────────────► │
│                                                                              │
└──────────────────────────────────────────────────────────────────────────── ┘
                                                              │
                                        ┌─────── Jetson ─────┤
                                        │  arm_server.py     │
                                        │  (FastAPI + pymycobot)
                                        │         │          │
                                        │         ▼          │
                                        │  [myCobot 280 M5]  │
                                        └────────────────────┘
```

## Behavior Tree Structure

```
GraspingTree (Sequence)
└── GraspWithRetry (Retry × 3)
    └── GraspAttempt (Sequence)
        ├── MoveToCaptureImagePose   SetJointValues  → MoveIt
        ├── OpenGripper              GripperControl  → HTTP
        ├── DetectObjects            YoloDetectFromTopic ← /yolo/detections
        ├── HandleTargetSelection (Selector)
        │   ├── FindTarget (Sequence)
        │   │   └── SelectTarget     SelectYoloTarget
        │   └── NoObjectFound (Sequence)
        │       └── NoObjectStopsTree  Failure
        ├── TransformTargetToBase    TransformPose   ← TF
        ├── LidarRefinePosition      LidarRefinePosition ← /scan
        ├── MakeApproachPose         OffsetPose
        ├── MoveAboveObject          SetPose         → MoveIt
        ├── MakeGraspPose            CurrentPoseWithOffset
        ├── ApplyGraspCorrection     ApplyGraspCorrection (ML model)
        ├── DescendToGrasp           SetPose (cartesian) → MoveIt
        ├── CloseGripper1            GripperControl  → HTTP
        ├── CloseGripper2            GripperControl  → HTTP
        ├── LiftObject               SetPose         → MoveIt
        ├── VerifyGraspWithLidar     VerifyGraspWithLidar ← /scan
        ├── RotateToDropZone         SetJointValues  → MoveIt
        └── ReleaseObject            GripperControl  → HTTP
```

## Data Flow: Object Detection → Grasp Pose

```
/depth/image_raw  ─┐
/color/image_raw  ─┤─► stereo_yolo_node
                   │        │
                   │   /yolo/detections  (class, 2D bbox, 3D pose in camera_link frame)
                   │        │
                   │   YoloDetectFromTopic  (BT: reads topic, stores in blackboard)
                   │        │
                   │   SelectYoloTarget    (BT: filters by target_class)
                   │        │
                   │   TransformPose       (TF: camera_link → base_link)
                   │        │
/scan  ────────────┘   LidarRefinePosition (adjusts XY from LIDAR scan)
                            │
                       OffsetPose          (adds approach offset: +14.5cm Z)
                            │
                       SetPose → MoveIt    (arm moves above object)
                            │
                       CurrentPoseWithOffset  (descend target: -7cm Z)
                            │
                       ApplyGraspCorrection   (ML: corrects X offset vs depth)
                            │
                       SetPose (cartesian) → MoveIt  (arm descends to grasp)
```

## TF Tree

```
world
└── base_link
    ├── link1 → link2 → link3 → link4 → link5 → link6 → gripper_base
    ├── laser          (LIDAR — static TF from launch)
    └── camera_link    (Astra — static TF from launch)
        ├── camera_depth_frame
        └── camera_color_frame
```
