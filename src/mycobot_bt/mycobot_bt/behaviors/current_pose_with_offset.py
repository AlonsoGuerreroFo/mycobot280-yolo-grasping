import rclpy
import py_trees
from py_trees.common import Access
from geometry_msgs.msg import PoseStamped
import tf2_ros


class CurrentPoseWithOffset(py_trees.behaviour.Behaviour):
    """
    Lee la pose actual del end-effector vía TF2 y la escribe en el blackboard
    con un offset en Z. Útil para crear un target de descenso que respete la
    orientación real del brazo (ej. después de AlignGripperY).
    """

    def __init__(
        self,
        name: str,
        node=None,
        output_key: str = "current_pose_offset",
        offset_x: float = 0.0,
        offset_y: float = 0.0,
        offset_z: float = 0.0,
        end_effector_frame: str = "gripper_base",
        target_frame: str = "base_link",
    ):
        super().__init__(name)
        self.node = node
        self.output_key = output_key
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.offset_z = offset_z
        self.end_effector_frame = end_effector_frame
        self.target_frame = target_frame

        self.tf_buffer = None
        self.tf_listener = None

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(output_key, Access.WRITE)

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        if self.node is None:
            raise RuntimeError("CurrentPoseWithOffset requiere un nodo ROS")
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.node)

    def update(self):
        try:
            tf_stamped = self.tf_buffer.lookup_transform(
                self.target_frame,
                self.end_effector_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0),
            )
        except Exception as e:
            self.node.get_logger().warn(
                f"[{self.name}] TF lookup {self.end_effector_frame}→"
                f"{self.target_frame} falló: {e}"
            )
            return py_trees.common.Status.FAILURE

        pose = PoseStamped()
        pose.header.frame_id = self.target_frame
        pose.header.stamp = self.node.get_clock().now().to_msg()
        t = tf_stamped.transform.translation
        pose.pose.position.x = t.x + self.offset_x
        pose.pose.position.y = t.y + self.offset_y
        pose.pose.position.z = t.z + self.offset_z
        pose.pose.orientation = tf_stamped.transform.rotation

        setattr(self.bb, self.output_key, pose)

        self.node.get_logger().info(
            f"[{self.name}] Grasp pose desde TF: "
            f"({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f}, "
            f"{pose.pose.position.z:.3f}) m con orientación actual"
        )
        return py_trees.common.Status.SUCCESS
