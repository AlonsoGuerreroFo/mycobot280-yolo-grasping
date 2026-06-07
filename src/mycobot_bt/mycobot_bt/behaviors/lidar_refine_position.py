import math

import numpy as np
import py_trees
import rclpy
from copy import deepcopy
from py_trees.common import Access
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseStamped
import tf2_ros


class LidarRefinePosition(py_trees.behaviour.Behaviour):
    """
    Refina la posición X/Y del objeto en el blackboard usando el scan del LIDAR.

    Lee selected_yolo_pose_base_link (pose YOLO ya en base_link), busca el cluster
    de puntos LIDAR más cercano en un radio de búsqueda y actualiza la pose con la
    mediana del cluster. También guarda la posición refinada en lidar_object_position
    para que VerifyGraspWithLidar pueda comprobar post-grasp si el objeto fue levantado.

    Si no hay scan disponible o el cluster tiene muy pocos puntos, pasa sin modificar
    nada (degradación graceful) para no bloquear el pipeline.
    """

    def __init__(
        self,
        name: str,
        node,
        pose_key: str = "selected_yolo_pose_base_link",
        lidar_position_key: str = "lidar_object_position",
        scan_topic: str = "/scan",
        lidar_frame: str = "laser",
        base_frame: str = "base_link",
        search_radius: float = 0.05,
        min_points: int = 3,
        max_correction_m: float = 0.04,
    ):
        super().__init__(name)
        self.node = node
        self.pose_key = pose_key
        self.lidar_position_key = lidar_position_key
        self.scan_topic = scan_topic
        self.lidar_frame = lidar_frame
        self.base_frame = base_frame
        self.search_radius = search_radius
        self.min_points = min_points
        self.max_correction_m = max_correction_m

        self._scan_msg = None
        self.tf_buffer = None
        self.tf_listener = None

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.pose_key, Access.WRITE)
        self.bb.register_key(self.lidar_position_key, Access.WRITE)

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        if self.node is None:
            raise RuntimeError("LidarRefinePosition requiere un nodo ROS")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)
        self.node.create_subscription(LaserScan, self.scan_topic, self._scan_cb, 10)

    def _scan_cb(self, msg: LaserScan):
        self._scan_msg = msg

    def _scan_to_base_link(self, scan: LaserScan):
        """Convierte puntos del scan a coordenadas base_link (2D). Retorna (N,2) o None."""
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.lidar_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
        except Exception as e:
            self.node.get_logger().warn(
                f"[{self.name}] TF {self.lidar_frame}→{self.base_frame}: {e}",
                throttle_duration_sec=5.0,
            )
            return None

        t = tf_stamped.transform.translation
        q = tf_stamped.transform.rotation
        # Extraer yaw del cuaternión (el LIDAR 2D solo vive en el plano XY)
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

        xl = r * np.cos(a)
        yl = r * np.sin(a)
        x_base = c * xl - s * yl + t.x
        y_base = s * xl + c * yl + t.y

        return np.stack([x_base, y_base], axis=1)

    def update(self):
        pose: PoseStamped = getattr(self.bb, self.pose_key, None)
        if pose is None:
            self.node.get_logger().warn(f"[{self.name}] Sin pose YOLO en blackboard — skip")
            return py_trees.common.Status.SUCCESS

        target_x = pose.pose.position.x
        target_y = pose.pose.position.y

        if self._scan_msg is None:
            self.node.get_logger().warn(
                f"[{self.name}] Sin scan todavía — usando pose YOLO sin refinar"
            )
            setattr(self.bb, self.lidar_position_key, (target_x, target_y))
            return py_trees.common.Status.SUCCESS

        pts = self._scan_to_base_link(self._scan_msg)
        if pts is None:
            setattr(self.bb, self.lidar_position_key, (target_x, target_y))
            return py_trees.common.Status.SUCCESS

        dist = np.sqrt((pts[:, 0] - target_x) ** 2 + (pts[:, 1] - target_y) ** 2)
        cluster = pts[dist < self.search_radius]

        if len(cluster) < self.min_points:
            self.node.get_logger().warn(
                f"[{self.name}] Cluster insuficiente ({len(cluster)} pts cerca de "
                f"({target_x:.3f},{target_y:.3f})) — usando pose YOLO sin refinar"
            )
            setattr(self.bb, self.lidar_position_key, (target_x, target_y))
            return py_trees.common.Status.SUCCESS

        refined_x = float(np.median(cluster[:, 0]))
        refined_y = float(np.median(cluster[:, 1]))
        dx = refined_x - target_x
        dy = refined_y - target_y
        delta_total = math.sqrt(dx**2 + dy**2)

        # Sanity check: si la corrección supera max_correction_m probablemente
        # el cluster es ruido (pata de mesa, brazo del robot, otro objeto).
        if delta_total > self.max_correction_m:
            self.node.get_logger().warn(
                f"[{self.name}] Corrección demasiado grande ({delta_total*100:.1f} cm > "
                f"{self.max_correction_m*100:.0f} cm) — descartando, usando pose YOLO"
            )
            setattr(self.bb, self.lidar_position_key, (target_x, target_y))
            return py_trees.common.Status.SUCCESS

        self.node.get_logger().info(
            f"[{self.name}] YOLO ({target_x:.3f},{target_y:.3f}) → "
            f"LIDAR ({refined_x:.3f},{refined_y:.3f})  "
            f"Δ=({dx*100:+.1f},{dy*100:+.1f}) cm  [{len(cluster)} pts]"
        )

        refined_pose = deepcopy(pose)
        refined_pose.pose.position.x = refined_x
        refined_pose.pose.position.y = refined_y
        setattr(self.bb, self.pose_key, refined_pose)
        setattr(self.bb, self.lidar_position_key, (refined_x, refined_y))

        return py_trees.common.Status.SUCCESS
