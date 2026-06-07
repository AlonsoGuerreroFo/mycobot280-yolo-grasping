import math

import rclpy
import py_trees
from py_trees.common import Access
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
import tf2_ros

from mycobot_pose_action.action import SetJoints
from mycobot_bt.debug_pub import bt_debug

JOINT_ORDER = [
    'link1_to_link2', 'link2_to_link3', 'link3_to_link4',
    'link4_to_link5', 'link5_to_link6', 'link6_to_link6_flange',
]


def _gripper_heading(q):
    """Ángulo del eje X del gripper proyectado en el plano XY de base_link.

    Cuando el gripper apunta hacia abajo, este ángulo indica la dirección
    de los dedos en el plano horizontal (independiente de cuánto gire
    cada joint intermedio).
    """
    x, y, z, w = q.x, q.y, q.z, q.w
    # Primera columna de la matriz de rotación (eje X del gripper en base_link)
    rx = 1.0 - 2.0 * (y*y + z*z)
    ry = 2.0 * (x*y + w*z)
    return math.atan2(ry, rx)


class AlignGripperY(py_trees.behaviour.Behaviour):
    """Gira solo joint6 para alinear los dedos con el eje Y de base_link.

    En lugar de la fórmula analítica (que solo compensa joint1), lee la
    orientación actual del gripper desde TF2, calcula el delta real necesario
    y lo aplica al joint6 actual. Esto funciona correctamente para cualquier
    posición de los joints intermedios.

    Fórmula:
        heading_actual  = ángulo del eje X del gripper en plano XY (desde TF)
        heading_deseado = π/2 - theta + angle_offset
        delta           = heading_deseado - heading_actual  (normalizado)
        joint6_nuevo    = joint6_actual + delta
    """

    def __init__(self, name: str, node, planning_time: float = 10.0,
                 angle_offset_deg: float = 0.0):
        super().__init__(name)
        self.node          = node
        self.planning_time = planning_time
        self.angle_offset  = math.radians(angle_offset_deg)
        self._joint_sub    = None
        self._client       = None
        self._tf_buffer    = None
        self._tf_listener  = None
        self._current_joints = None
        self._goal_future  = None
        self._result_future = None
        self._goal_sent    = False

    def setup(self, **kwargs):
        self._joint_sub = self.node.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)
        self._client = ActionClient(self.node, SetJoints, '/set_joints')
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self.node)
        self._bb = py_trees.blackboard.Client(name="AlignGripperY_BB")
        self._bb.register_key("target_bbox_w", Access.READ)
        self._bb.register_key("target_bbox_h", Access.READ)

    def _joint_cb(self, msg: JointState):
        joint_map = {name: msg.position[i] for i, name in enumerate(msg.name)}
        if all(j in joint_map for j in JOINT_ORDER):
            self._current_joints = [joint_map[j] for j in JOINT_ORDER]

    def initialise(self):
        self._goal_future   = None
        self._result_future = None
        self._goal_sent     = False

    def update(self):
        # Fase 1 — calcular y enviar goal
        if not self._goal_sent:
            if self._current_joints is None:
                return py_trees.common.Status.RUNNING

            if not self._client.wait_for_server(timeout_sec=0.1):
                bt_debug(self.node, "AlignGripperY: action server /set_joints no disponible")
                return py_trees.common.Status.FAILURE

            # Leer orientación real del gripper desde TF (incluye efecto de todos los joints)
            try:
                tf = self._tf_buffer.lookup_transform(
                    'base_link', 'gripper_base',
                    rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=1.0),
                )
            except Exception as e:
                bt_debug(self.node, f"AlignGripperY: TF lookup falló: {e}")
                return py_trees.common.Status.FAILURE

            current_heading = _gripper_heading(tf.transform.rotation)

            bbox_w = float(getattr(self._bb, "target_bbox_w", 1.0) or 1.0)
            bbox_h = float(getattr(self._bb, "target_bbox_h", 1.0) or 1.0)
            theta = math.atan2(bbox_w, bbox_h)   # 0=portrait, π/2=landscape

            desired_heading = math.pi / 2.0 - theta + self.angle_offset
            delta = desired_heading - current_heading
            while delta >  math.pi: delta -= 2.0 * math.pi
            while delta < -math.pi: delta += 2.0 * math.pi

            joints = list(self._current_joints)
            joint6_target = joints[5] + delta
            while joint6_target >  math.pi: joint6_target -= 2.0 * math.pi
            while joint6_target < -math.pi: joint6_target += 2.0 * math.pi
            joints[5] = joint6_target

            goal = SetJoints.Goal()
            goal.joint_values         = [float(j) for j in joints]
            goal.planning_group       = "arm"
            goal.execute              = True
            goal.velocity_scaling     = 0.5
            goal.acceleration_scaling = 0.5
            goal.planning_time        = float(self.planning_time)
            goal.planning_attempts    = 5

            self._goal_future = self._client.send_goal_async(goal)
            self._goal_sent   = True
            bt_debug(self.node,
                f"Alineando garra — bbox={bbox_w:.0f}x{bbox_h:.0f}px "
                f"θ={math.degrees(theta):.1f}° "
                f"heading actual={math.degrees(current_heading):.1f}° "
                f"→ deseado={math.degrees(desired_heading):.1f}° "
                f"Δ={math.degrees(delta):.1f}° → joint6={math.degrees(joint6_target):.1f}°")
            return py_trees.common.Status.RUNNING

        # Fase 2 — esperar aceptación del goal
        if self._result_future is None:
            if not self._goal_future.done():
                return py_trees.common.Status.RUNNING
            handle = self._goal_future.result()
            if not handle.accepted:
                bt_debug(self.node, "AlignGripperY: goal rechazado por el planificador")
                return py_trees.common.Status.FAILURE
            self._result_future = handle.get_result_async()
            return py_trees.common.Status.RUNNING

        # Fase 3 — esperar resultado
        if not self._result_future.done():
            return py_trees.common.Status.RUNNING

        result = self._result_future.result().result
        if result.success:
            bt_debug(self.node, "Garra alineada con eje Y")
            return py_trees.common.Status.SUCCESS

        bt_debug(self.node, f"AlignGripperY falló: {result.message}")
        return py_trees.common.Status.FAILURE
