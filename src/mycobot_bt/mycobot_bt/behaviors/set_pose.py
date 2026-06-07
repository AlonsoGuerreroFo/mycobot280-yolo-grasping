from geometry_msgs.msg import PoseStamped
import py_trees
from py_trees.common import Access
from rclpy.action import ActionClient

from mycobot_pose_action.action import SetPose as SetPoseAction
from mycobot_bt.debug_pub import bt_debug


class SetPose(py_trees.behaviour.Behaviour):
    """Leaf BT que envía una pose goal al action server set_pose_action_server."""

    def __init__(
        self,
        name: str,
        node=None,
        pose: PoseStamped = None,
        pose_key: str = "arm_target_pose",
        group_name: str = "arm",
        pose_link: str = "gripper_base",
        execute: bool = False,
        cartesian: bool = False,
        position_only: bool = False,
        action_name: str = "/set_pose",
        velocity_scaling: float = 0.3,
        acceleration_scaling: float = 0.1,
        planning_time: float = 5.0,
        planning_attempts: int = 5,
        max_retries: int = 0,
    ):
        super().__init__(name)
        self.node = node
        self.pose = pose
        self.pose_key = pose_key
        self.group_name = group_name
        self.pose_link = pose_link
        self.execute = bool(execute)
        self.cartesian = bool(cartesian)
        self.position_only = bool(position_only)
        self.action_name = action_name
        self.velocity_scaling = velocity_scaling
        self.acceleration_scaling = acceleration_scaling
        self.planning_time = planning_time
        self.planning_attempts = planning_attempts
        self.max_retries = max(0, int(max_retries))

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.pose_key, Access.READ)

        self.client = None
        self.goal_future = None
        self.result_future = None
        self._goal_sent = False
        self._failed_to_start = False
        self._retries_used = 0
        self._move_logged = False

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        if self.node is None:
            raise RuntimeError("SetPose requires a ROS node")
        self.client = ActionClient(self.node, SetPoseAction, self.action_name)

    def initialise(self):
        self.goal_future = None
        self.result_future = None
        self._goal_sent = False
        self._failed_to_start = False
        self._retries_used = 0
        self._move_logged = False

        if not self.client.wait_for_server(timeout_sec=1.0):
            bt_debug(self.node, "Error: action server de movimiento no disponible")
            self._failed_to_start = True
            return

        target_pose = self.pose or getattr(self.bb, self.pose_key, None)
        if target_pose is None:
            bt_debug(self.node, "Error: no hay pose objetivo para mover el brazo")
            self._failed_to_start = True
            return

        self._send_goal(target_pose)

    def _send_goal(self, target_pose):
        goal = SetPoseAction.Goal()
        goal.target_pose = target_pose
        goal.planning_group = self.group_name
        goal.end_effector_link = self.pose_link
        goal.execute = self.execute
        goal.cartesian = self.cartesian
        goal.position_only = self.position_only
        goal.velocity_scaling = float(self.velocity_scaling)
        goal.acceleration_scaling = float(self.acceleration_scaling)
        goal.planning_time = float(self.planning_time)
        goal.planning_attempts = int(self.planning_attempts)

        p = target_pose.pose.position
        intento_str = (f" (reintento {self._retries_used}/{self.max_retries})"
                       if self._retries_used > 0 else "")
        bt_debug(self.node,
            f"Moviendo brazo a ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m{intento_str}...")

        self.goal_future = self.client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        self.result_future = None
        self._goal_sent = True
        self._move_logged = False

    def update(self):
        if self._failed_to_start:
            return py_trees.common.Status.FAILURE

        if not self._goal_sent or self.goal_future is None:
            return py_trees.common.Status.RUNNING

        if self.result_future is None:
            if not self.goal_future.done():
                return py_trees.common.Status.RUNNING
            goal_handle = self.goal_future.result()
            if not goal_handle.accepted:
                return self._retry_or_fail("movimiento rechazado por el planificador")
            if not self._move_logged:
                bt_debug(self.node, "Planificación aceptada — ejecutando movimiento...")
                self._move_logged = True
            self.result_future = goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        if not self.result_future.done():
            return py_trees.common.Status.RUNNING

        result = self.result_future.result().result
        if result.success:
            bt_debug(self.node, "Brazo llegó a la posición objetivo")
            return py_trees.common.Status.SUCCESS

        return self._retry_or_fail(result.message)

    def _retry_or_fail(self, reason: str):
        if self._retries_used >= self.max_retries:
            bt_debug(self.node, f"No se pudo mover el brazo: {reason}")
            return py_trees.common.Status.FAILURE
        self._retries_used += 1
        target_pose = self.pose or getattr(self.bb, self.pose_key, None)
        if target_pose is None:
            return py_trees.common.Status.FAILURE
        self._send_goal(target_pose)
        return py_trees.common.Status.RUNNING

    def _feedback_cb(self, feedback_msg):
        pass
