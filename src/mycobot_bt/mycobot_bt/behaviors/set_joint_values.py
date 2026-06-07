import py_trees
from rclpy.action import ActionClient
from py_trees.common import Access

from mycobot_pose_action.action import SetJoints
from mycobot_bt.debug_pub import bt_debug


class SetJointValues(py_trees.behaviour.Behaviour):
    """Leaf BT que envía un goal de joints al action server set_joints_action_server."""

    def __init__(
        self,
        name: str,
        node=None,
        joint_values=None,
        joint_values_key: str = "arm_joint_values",
        group_name: str = "arm",
        execute: bool = False,
        action_name: str = "/set_joints",
        velocity_scaling: float = 0.9,
        acceleration_scaling: float = 0.9,
        planning_time: float = 5.0,
        planning_attempts: int = 5,
    ):
        super().__init__(name)
        self.node = node
        self.joint_values = joint_values
        self.joint_values_key = joint_values_key
        self.group_name = group_name
        self.execute = bool(execute)
        self.action_name = action_name
        self.velocity_scaling = velocity_scaling
        self.acceleration_scaling = acceleration_scaling
        self.planning_time = planning_time
        self.planning_attempts = planning_attempts

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.joint_values_key, Access.READ)

        self.client = None
        self.goal_future = None
        self.result_future = None
        self._goal_sent = False
        self._failed_to_start = False
        self._executing_logged = False

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        if self.node is None:
            raise RuntimeError("SetJointValues requires a ROS node")
        self.client = ActionClient(self.node, SetJoints, self.action_name)

    def initialise(self):
        self.goal_future = None
        self.result_future = None
        self._goal_sent = False
        self._failed_to_start = False
        self._executing_logged = False

        if not self.client.wait_for_server(timeout_sec=1.0):
            bt_debug(self.node, "Error: action server de joints no disponible")
            self._failed_to_start = True
            return

        joint_values = self.joint_values or getattr(self.bb, self.joint_values_key, None)
        if joint_values is None:
            bt_debug(self.node, "Error: no hay valores de joints definidos")
            self._failed_to_start = True
            return

        goal = SetJoints.Goal()
        goal.joint_values = [float(v) for v in joint_values]
        goal.planning_group = self.group_name
        goal.execute = self.execute
        goal.velocity_scaling = float(self.velocity_scaling)
        goal.acceleration_scaling = float(self.acceleration_scaling)
        goal.planning_time = float(self.planning_time)
        goal.planning_attempts = int(self.planning_attempts)

        bt_debug(self.node, "Moviendo brazo a pose de captura...")
        self.goal_future = self.client.send_goal_async(goal, feedback_callback=self._feedback_cb)
        self._goal_sent = True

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
                bt_debug(self.node, "No se pudo llegar a la pose de captura — movimiento rechazado")
                return py_trees.common.Status.FAILURE
            if not self._executing_logged:
                bt_debug(self.node, "Ejecutando movimiento a pose de captura...")
                self._executing_logged = True
            self.result_future = goal_handle.get_result_async()
            return py_trees.common.Status.RUNNING

        if not self.result_future.done():
            return py_trees.common.Status.RUNNING

        result = self.result_future.result().result
        if result.success:
            bt_debug(self.node, "Brazo en pose de captura — listo para detectar")
            return py_trees.common.Status.SUCCESS

        bt_debug(self.node, f"No se pudo llegar a la pose de captura: {result.message}")
        return py_trees.common.Status.FAILURE

    def _feedback_cb(self, feedback_msg):
        pass
