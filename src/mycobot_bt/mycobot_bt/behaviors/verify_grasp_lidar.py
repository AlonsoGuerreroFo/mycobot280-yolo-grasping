import math

import numpy as np
import py_trees
import rclpy
from py_trees.common import Access
from sensor_msgs.msg import LaserScan
import tf2_ros


class VerifyGraspWithLidar(py_trees.behaviour.Behaviour):
    """
    Verifica si el objeto fue levantado comparando el scan actual con la posición
    guardada por LidarRefinePosition antes del descenso.

    - Si hay suficientes puntos en la posición original → objeto sigue en la mesa
      → retorna FAILURE para que el Retry decorator reintente el agarre.
    - Si no hay puntos → objeto fue levantado → retorna SUCCESS.
    - Si no hay scan o TF no disponible → asume éxito (no bloquea el pipeline).
    """

    def __init__(
        self,
        name: str,
        node,
        lidar_position_key: str = "lidar_object_position",
        scan_topic: str = "/scan",
        lidar_frame: str = "laser",
        base_frame: str = "base_link",
        search_radius: float = 0.08,
        min_points: int = 5,
    ):
        super().__init__(name)
        self.node = node
        self.lidar_position_key = lidar_position_key
        self.scan_topic = scan_topic
        self.lidar_frame = lidar_frame
        self.base_frame = base_frame
        self.search_radius = search_radius
        self.min_points = min_points

        self._scan_msg = None
        self.tf_buffer = None
        self.tf_listener = None

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.lidar_position_key, Access.READ)

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        if self.node is None:
            raise RuntimeError("VerifyGraspWithLidar requiere un nodo ROS")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self.node.create_subscription(LaserScan, self.scan_topic, self._scan_cb, 10)

    def _scan_cb(self, msg: LaserScan):
        self._scan_msg = msg

    def _count_points_near(self, target_x: float, target_y: float, scan: LaserScan) -> int:
        """Devuelve cuántos puntos del scan están dentro de search_radius en base_link.
        Retorna -1 si el TF no está disponible."""
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.lidar_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
        except Exception as e:
            self.node.get_logger().warn(
                f"[{self.name}] TF {self.lidar_frame}→{self.base_frame}: {e}"
            )
            return -1

        t = tf_stamped.transform.translation
        q = tf_stamped.transform.rotation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        c, s = math.cos(yaw), math.sin(yaw)

        ranges = np.array(scan.ranges, dtype=np.float32)
        angles = (
            np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
            + scan.angle_min
        )
        valid = (
            np.isfinite(ranges)
            & (ranges >= scan.range_min)
            & (ranges <= scan.range_max)
        )
        r, a = ranges[valid], angles[valid]
        xl, yl = r * np.cos(a), r * np.sin(a)
        x_base = c * xl - s * yl + t.x
        y_base = s * xl + c * yl + t.y

        dist = np.sqrt((x_base - target_x) ** 2 + (y_base - target_y) ** 2)
        return int(np.sum(dist < self.search_radius))

    def update(self):
        if self._scan_msg is None:
            self.node.get_logger().warn(
                f"[{self.name}] Sin scan — asumiendo grasp exitoso"
            )
            return py_trees.common.Status.SUCCESS

        lidar_pos = getattr(self.bb, self.lidar_position_key, None)
        if lidar_pos is None:
            self.node.get_logger().warn(
                f"[{self.name}] Sin posición LIDAR guardada — asumiendo grasp exitoso"
            )
            return py_trees.common.Status.SUCCESS

        target_x, target_y = lidar_pos
        n_pts = self._count_points_near(target_x, target_y, self._scan_msg)

        if n_pts < 0:
            # TF error — no bloqueamos el pipeline
            return py_trees.common.Status.SUCCESS

        if n_pts >= self.min_points:
            self.node.get_logger().warn(
                f"[{self.name}] Objeto sigue en mesa: {n_pts} pts cerca de "
                f"({target_x:.3f},{target_y:.3f}) m → FAILURE (reintentando agarre)"
            )
            return py_trees.common.Status.FAILURE

        self.node.get_logger().info(
            f"[{self.name}] Objeto levantado: {n_pts} pts en zona "
            f"({target_x:.3f},{target_y:.3f}) m → SUCCESS"
        )
        return py_trees.common.Status.SUCCESS
