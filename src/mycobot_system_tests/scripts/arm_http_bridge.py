#!/usr/bin/env python3
"""
Puente ROS2 → arm_server.py.

Suscribe /arm_controller/joint_trajectory, /gripper_cmd y /reset_joint6,
y los reenvía al arm_server.py (que corre standalone) vía HTTP.

Reemplaza a sync_plan.py cuando arm_server.py está activo.

Uso:
  Terminal 1:  python3 arm_server.py
  Terminal 2:  ros2 run mycobot_system_tests arm_http_bridge.py
"""

import math
import time

import requests
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32
from trajectory_msgs.msg import JointTrajectory

ARM_SERVER_URL = "http://10.42.0.1:8020"

JOINT_ORDER = [
    "link1_to_link2",
    "link2_to_link3",
    "link3_to_link4",
    "link4_to_link5",
    "link5_to_link6",
    "link6_to_link6_flange",
]

ROBOT_SPEED = 35


class ArmHttpBridge(Node):
    def __init__(self):
        super().__init__("arm_http_bridge")

        self._wait_for_server()

        self.create_subscription(
            JointTrajectory,
            "/arm_controller/joint_trajectory",
            self._trajectory_cb,
            10,
        )
        self.create_subscription(Int32, "/gripper_cmd",   self._gripper_cb,     10)
        self.create_subscription(Int32, "/reset_joint6", self._reset_joint6_cb, 10)

        self.get_logger().info(f"Bridge listo → {ARM_SERVER_URL}")

    # ------------------------------------------------------------------ #

    def _wait_for_server(self, timeout: float = 10.0):
        """Espera a que arm_server.py esté disponible antes de suscribir."""
        deadline = time.time() + timeout
        while time.time() < deadline:
            try:
                r = requests.get(f"{ARM_SERVER_URL}/api/status", timeout=1.0)
                if r.status_code == 200:
                    self.get_logger().info("arm_server.py disponible.")
                    return
            except Exception:
                pass
            self.get_logger().warn("Esperando arm_server.py...", throttle_duration_sec=2.0)
            time.sleep(1.0)
        self.get_logger().error(
            f"arm_server.py no responde en {ARM_SERVER_URL} — continuando de todas formas"
        )

    def _trajectory_cb(self, msg: JointTrajectory):
        if not msg.points:
            return

        # Construir índice: nombre de joint → posición en el mensaje
        joint_map = {name: i for i, name in enumerate(msg.joint_names)}
        indices = []
        for joint in JOINT_ORDER:
            if joint not in joint_map:
                self.get_logger().warn(f"Joint '{joint}' no está en la trayectoria — ignorando")
                return
            indices.append(joint_map[joint])

        prev_time = 0.0

        for point in msg.points:
            angles_rad = [point.positions[i] for i in indices]

            try:
                r = requests.post(
                    f"{ARM_SERVER_URL}/joints/rad",
                    json={"angles_rad": angles_rad, "speed": ROBOT_SPEED},
                    timeout=3.0,
                )
                r.raise_for_status()
                deg = [round(math.degrees(a), 1) for a in angles_rad]
                self.get_logger().info(f"→ {deg}°")
            except Exception as e:
                self.get_logger().error(f"HTTP error: {e}")
                continue

            # Respetar el tiempo entre waypoints
            t = point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
            wait = t - prev_time
            if wait > 0.0:
                time.sleep(wait)
            prev_time = t

    def _reset_joint6_cb(self, msg: Int32):
        target_deg = float(msg.data)
        try:
            r = requests.get(f"{ARM_SERVER_URL}/joints", timeout=3.0)
            r.raise_for_status()
            angles = r.json().get("angles")
            if not angles or len(angles) != 6:
                self.get_logger().error("reset_joint6: respuesta inesperada de GET /joints")
                return
            angles[5] = target_deg
            r2 = requests.post(
                f"{ARM_SERVER_URL}/joints",
                json={"angles": angles, "speed": ROBOT_SPEED},
                timeout=3.0,
            )
            r2.raise_for_status()
            self.get_logger().info(f"reset_joint6 → joint6={target_deg}°  angles={[round(a,1) for a in angles]}")
        except Exception as e:
            self.get_logger().error(f"reset_joint6 HTTP error: {e}")

    def _gripper_cb(self, msg: Int32):
        value = max(0, min(100, msg.data))
        try:
            r = requests.post(
                f"{ARM_SERVER_URL}/gripper",
                json={"value": value},
                timeout=3.0,
            )
            r.raise_for_status()
            self.get_logger().info(f"Gripper → {value}")
        except Exception as e:
            self.get_logger().error(f"Gripper HTTP error: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = ArmHttpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
