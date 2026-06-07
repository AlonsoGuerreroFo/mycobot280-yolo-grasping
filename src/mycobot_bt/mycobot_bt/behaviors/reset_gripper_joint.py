import py_trees
from std_msgs.msg import Int32
from mycobot_bt.debug_pub import bt_debug


class ResetGripperJoint(py_trees.behaviour.Behaviour):
    """
    Publica en /reset_joint6 para que sync_plan.py lea los ángulos reales
    del robot y ponga joint6=0 (garra recta) directamente vía pymycobot.
    """

    def __init__(self, name: str, node, motion_sec: float = 2.0):
        super().__init__(name)
        self.node = node
        self.motion_sec = motion_sec
        self._pub = None
        self._sent = False
        self._deadline = None

    def setup(self, **kwargs):
        self.node = self.node or kwargs.get("node")
        self._pub = self.node.create_publisher(Int32, '/reset_joint6', 10)

    def initialise(self):
        self._sent = False
        self._deadline = None

    def update(self):
        if not self._sent:
            self._pub.publish(Int32(data=0))
            wait = self.motion_sec + 1.0
            self._deadline = (
                self.node.get_clock().now().nanoseconds + int(wait * 1e9)
            )
            self._sent = True
            bt_debug(self.node, "Reseteando joint6 a 0° (garra recta)...")
            return py_trees.common.Status.RUNNING

        if self.node.get_clock().now().nanoseconds < self._deadline:
            return py_trees.common.Status.RUNNING

        bt_debug(self.node, "Garra recta (joint6 = 0°)")
        return py_trees.common.Status.SUCCESS
