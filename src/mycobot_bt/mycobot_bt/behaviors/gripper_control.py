import py_trees
from std_msgs.msg import Int32

from mycobot_bt.debug_pub import bt_debug

GRIPPER_OPEN  = 100
GRIPPER_CLOSE = 0


class GripperControl(py_trees.behaviour.Behaviour):
    """Abre o cierra la garra publicando en /gripper_cmd.

    sync_plan.py suscribe ese tópico y ejecuta set_gripper_value() via pymycobot,
    reutilizando su conexión serial sin conflicto de puerto.
    """

    def __init__(self, name: str, node, value: int = GRIPPER_CLOSE, wait_sec: float = 2.0):
        super().__init__(name)
        self.node     = node
        self.value    = max(0, min(100, int(value)))
        self.wait_sec = float(wait_sec)
        self._pub      = None
        self._deadline = None

    def setup(self, **kwargs):
        self._pub = self.node.create_publisher(Int32, '/gripper_cmd', 10)

    def initialise(self):
        self._deadline = None

    def update(self):
        if self._deadline is None:
            msg = Int32()
            msg.data = self.value
            self._pub.publish(msg)
            accion = "Cerrando" if self.value < 50 else "Abriendo"
            bt_debug(self.node, f"{accion} garra (valor {self.value})...")
            self._deadline = (
                self.node.get_clock().now().nanoseconds + int(self.wait_sec * 1e9)
            )
            return py_trees.common.Status.RUNNING

        if self.node.get_clock().now().nanoseconds < self._deadline:
            return py_trees.common.Status.RUNNING

        estado = "cerrada" if self.value < 50 else "abierta"
        bt_debug(self.node, f"Garra {estado}")
        return py_trees.common.Status.SUCCESS
