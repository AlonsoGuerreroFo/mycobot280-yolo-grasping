# Third-Party Notices

## automaticaddison/mycobot_ros2

The following packages in `src/` are derived from
[automaticaddison/mycobot_ros2](https://github.com/automaticaddison/mycobot_ros2)
and are licensed under the **BSD 3-Clause License**:

| Package | Origin | Changes made |
|---|---|---|
| `src/mycobot_description` | automaticaddison/mycobot_ros2 | Unmodified — URDF and meshes for myCobot 280 |
| `src/mycobot_moveit_config` | automaticaddison/mycobot_ros2 | Modified — added `real_robot.launch.py` for physical robot (no Gazebo), added Pilz/STOMP planners |
| `src/mycobot_system_tests` | automaticaddison/mycobot_ros2 | Extended — added `arm_http_bridge.py`, `arm_server.py`, and `sync_plan.py` for HTTP-based robot control |

### BSD 3-Clause License (automaticaddison/mycobot_ros2)

```
Copyright (c) automaticaddison
All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

   * Redistributions of source code must retain the above copyright
     notice, this list of conditions and the following disclaimer.

   * Redistributions in binary form must reproduce the above copyright
     notice, this list of conditions and the following disclaimer in the
     documentation and/or other materials provided with the distribution.

   * Neither the name of the copyright holder nor the names of its
     contributors may be used to endorse or promote products derived from
     this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
POSSIBILITY OF SUCH DAMAGE.
```

---

## External Dependencies (not included in this repository)

The following packages are required but are **not** part of this repository.
Install them separately following their own instructions:

| Package | Source | Purpose |
|---|---|---|
| `sllidar_ros2` | [Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) | RPLIDAR S3 driver |
| `astra_camera` | [orbbec/ros2_astra_camera](https://github.com/orbbec/ros2_astra_camera) | Orbbec Astra depth driver |
| `usb_cam` | [ros-drivers/usb_cam](https://github.com/ros-drivers/usb_cam) | Astra color camera via UVC |
