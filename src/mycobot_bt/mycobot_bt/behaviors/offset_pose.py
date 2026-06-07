import math
from copy import deepcopy

from geometry_msgs.msg import TransformStamped
import py_trees
from py_trees.common import Access
from tf2_ros import StaticTransformBroadcaster

from mycobot_bt.debug_pub import bt_debug

# Límites del workspace del myCobot 280 M5 en metros (frame base_link)
_WS_X = (-0.10, 0.28)
_WS_Y = (-0.28, 0.28)
_WS_Z = (0.02, 0.40)


def _pointing_down_quat(target_x: float, target_y: float, gripper_yaw: float = 0.0):
    """Quaternion [x,y,z,w] para gripper_base apuntando verticalmente hacia abajo.

    El eje Y de gripper_base es el eje de aproximación. Para apuntar en -Z de
    base_link con el eje X orientado hacia el objeto, usamos:
      R = [[cos θ,  0, -sin θ],
           [sin θ,  0,  cos θ],
           [0,     -1,   0   ]]
    donde θ = atan2(target_y, target_x).
    Verificado contra quaternion capturado con tf2_echo a joint1 = -165°.
    """
    theta = math.atan2(target_y, target_x) - gripper_yaw
    c = math.cos(theta)
    s = math.sin(theta)
    # Traza = R[0,0]+R[1,1]+R[2,2] = c + 0 + 0 = c
    trace = c
    if trace > 0.0:
        sq = 0.5 / math.sqrt(trace + 1.0)
        w = 0.25 / sq
        x = (-1.0 - c) * sq   # (R[2,1] - R[1,2]) * sq = (-1 - c) * sq
        y = -s * sq            # (R[0,2] - R[2,0]) * sq = (-s - 0) * sq
        z = s * sq             # (R[1,0] - R[0,1]) * sq = (s - 0) * sq
    elif c > -1.0:
        # Componente dominante: buscar la mayor diagonal
        # R[0,0]=c, R[1,1]=0, R[2,2]=0 → dominante según c
        sq = 2.0 * math.sqrt(max(0.0, 1.0 + c - 0.0 - 0.0))
        w = (-1.0 - c) / sq if sq > 1e-9 else 0.0
        x = 0.25 * sq
        y = (0.0 + s) / sq if sq > 1e-9 else 0.0   # (R[0,1]+R[1,0])/sq = (0+s)/sq
        z = (-s + 0.0) / sq if sq > 1e-9 else 0.0  # (R[0,2]+R[2,0])/sq = (-s+0)/sq
    else:
        # θ ≈ ±180°, c ≈ -1: usar componente z dominante (R[2,2]=0, no aplica)
        # Fallback: cuaternion para 180° alrededor de eje Z
        x, y, z, w = 0.0, 0.0, 1.0, 0.0
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm > 1e-9:
        x, y, z, w = x/norm, y/norm, z/norm, w/norm
    return float(x), float(y), float(z), float(w)


class OffsetPose(py_trees.behaviour.Behaviour):
    """Copia un PoseStamped del blackboard y aplica un offset XYZ."""

    def __init__(
        self,
        name: str,
        node,
        input_key: str = "selected_yolo_pose",
        output_key: str = "arm_target_pose",
        offset_x: float = 0.0,
        offset_y: float = 0.0,
        offset_z: float = 0.0,
        fixed_z: float = None,
        orientation_xyzw=None,
        pointing_down: bool = False,
        gripper_yaw: float = 0.0,
        debug_child_frame_id: str = "",
    ):
        super().__init__(name)
        self.node = node
        self.input_key = input_key
        self.output_key = output_key
        self.offset_x = float(offset_x)
        self.offset_y = float(offset_y)
        self.offset_z = float(offset_z)
        self.fixed_z = float(fixed_z) if fixed_z is not None else None
        self.orientation_xyzw = orientation_xyzw
        self.pointing_down = pointing_down
        self.gripper_yaw = float(gripper_yaw)
        self.debug_child_frame_id = debug_child_frame_id

        self.bb = py_trees.blackboard.Client(name=f"{name}_BB")
        self.bb.register_key(self.input_key, Access.READ)
        self.bb.register_key(self.output_key, Access.WRITE)
        self.broadcaster = None

    def setup(self, **kwargs):
        self.broadcaster = StaticTransformBroadcaster(self.node)

    def update(self):
        source_pose = getattr(self.bb, self.input_key, None)
        if source_pose is None:
            bt_debug(self.node, "Error: no hay pose base para calcular aproximación")
            return py_trees.common.Status.FAILURE

        target_pose = deepcopy(source_pose)
        target_pose.pose.position.x += self.offset_x
        target_pose.pose.position.y += self.offset_y
        if self.fixed_z is not None:
            target_pose.pose.position.z = self.fixed_z + self.offset_z
        else:
            target_pose.pose.position.z += self.offset_z
        if self.pointing_down:
            qx, qy, qz, qw = _pointing_down_quat(
                target_pose.pose.position.x,
                target_pose.pose.position.y,
                self.gripper_yaw,
            )
            target_pose.pose.orientation.x = qx
            target_pose.pose.orientation.y = qy
            target_pose.pose.orientation.z = qz
            target_pose.pose.orientation.w = qw
        elif self.orientation_xyzw is not None:
            target_pose.pose.orientation.x = float(self.orientation_xyzw[0])
            target_pose.pose.orientation.y = float(self.orientation_xyzw[1])
            target_pose.pose.orientation.z = float(self.orientation_xyzw[2])
            target_pose.pose.orientation.w = float(self.orientation_xyzw[3])

        p = target_pose.pose.position

        # Verificar si la pose de aproximación está dentro del workspace
        if not (_WS_X[0] <= p.x <= _WS_X[1] and
                _WS_Y[0] <= p.y <= _WS_Y[1] and
                _WS_Z[0] <= p.z <= _WS_Z[1]):
            bt_debug(self.node,
                f"Objeto fuera del alcance del brazo — "
                f"posición de aproximación ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m "
                f"fuera del workspace "
                f"x{list(_WS_X)} y{list(_WS_Y)} z{list(_WS_Z)}")
            return py_trees.common.Status.FAILURE

        setattr(self.bb, self.output_key, target_pose)
        self._publish_debug_tf(target_pose)

        bt_debug(self.node,
            f"Punto de aproximación calculado: ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}) m")
        return py_trees.common.Status.SUCCESS

    def _publish_debug_tf(self, pose):
        if self.broadcaster is None or not self.debug_child_frame_id:
            return
        transform = TransformStamped()
        transform.header.stamp = self.node.get_clock().now().to_msg()
        transform.header.frame_id = pose.header.frame_id
        transform.child_frame_id = self.debug_child_frame_id
        transform.transform.translation.x = pose.pose.position.x
        transform.transform.translation.y = pose.pose.position.y
        transform.transform.translation.z = pose.pose.position.z
        transform.transform.rotation = pose.pose.orientation
        self.broadcaster.sendTransform(transform)
