# Hardware Setup and Calibration

## Physical Setup

```
          ┌──────────────────────────────────┐
          │         Astra camera             │
          │     (mounted above, angled)      │
          │        x=0.615m front            │
          │        y=-0.25m right            │
          │        z=0.41m height            │
          │        pitch=28° downward        │
          └──────────────────────────────────┘

                [myCobot 280 M5]
                 base_link (origin)

  ←── LIDAR ───
  x=0.015m front
  y=-0.48m  right
  z=0.04m   height
  yaw=-90°  (points toward robot)
```

## Camera TF Calibration

The camera is mounted inverted (upside down) and tilted 28° downward.
The static TF in `grasping_tree.launch.py` encodes this:

```python
'--roll',  '0',
'--pitch', '0.4887',   # +28° — sign is inverted when composed with yaw=π
'--yaw',   '3.1416',   # π = camera mounted backwards
```

To re-calibrate:
1. Print an ArUco marker and place it at a known position relative to `base_link`
2. Publish the TF and compare the detected marker pose vs the known position
3. Adjust `x`, `y`, `z`, `pitch`, `yaw` until poses match

## LIDAR TF Calibration

The LIDAR is mounted to the side with `inverted: True` (motor cable faces down).

```python
_LIDAR_TF = dict(x='0.015', y='-0.48', z='0.04', yaw='-1.5708')
```

To re-calibrate:
1. Place a known obstacle (e.g. a box) at a measured distance from `base_link`
2. Echo `/scan` and check that the range matches the known distance
3. Adjust `x`, `y`, `yaw` until LIDAR detections align with the robot frame

## System Requirements

| Component | Version |
|---|---|
| OS | Ubuntu 24.04 LTS |
| ROS2 | Jazzy |
| Python | 3.12+ |

## USB Devices

| Device | Port | Baud rate |
|---|---|---|
| RPLIDAR S3 | `/dev/ttyUSB0` | 1,000,000 |
| Astra depth | USB (auto, via serial `18011010143`) | — |
| Astra color | `/dev/video2` | — |

If ports differ on your machine, update `grasping_tree.launch.py` and `astra_yolo.launch.py`.

## Jetson Network

The Jetson must be connected to the same LAN as the PC.

| Setting | Value |
|---|---|
| Jetson IP | `10.42.0.1` |
| arm_server port | `8020` |

To change the IP, edit `ARM_SERVER_URL` in:
- `src/mycobot_system_tests/scripts/arm_http_bridge.py`
- `jetson/arm_server.py` (the `host` parameter in `uvicorn.run`)
- `grasping_tree.launch.py` (the home pose command around line 322)
