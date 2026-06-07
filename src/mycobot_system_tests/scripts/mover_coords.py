#!/usr/bin/env python3
"""
Mueve el myCobot 280 M5 a coordenadas XYZ ingresadas por teclado.
- MoveItPy: solo planea (IK + trayectoria)
- ActionClient directo: ejecuta con timeout (evita bloqueo por DDS QoS)

Requiere controllers.launch.py corriendo en otra terminal:
  ros2 launch mycobot_moveit_config controllers.launch.py

Uso:
  ros2 run mycobot_system_tests mover_coords.py
"""
import os
import time
import threading

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from trajectory_msgs.msg import JointTrajectory
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit.planning import MoveItPy

ROBOT_NAME = 'mycobot_280'
PKG_MOVEIT = 'mycobot_moveit_config'
PKG_DESC   = 'mycobot_description'
TIP_LINK   = 'gripper_base'
FRAME_ID   = 'base_link'

WORKSPACE = """
  Workspace (metros):
    x :  0.05 a  0.28   (frente del brazo)
    y : -0.25 a  0.25   (izquierda / derecha)
    z :  0.05 a  0.38   (altura)
  Ejemplo: 0.20 0.00 0.20
"""


class ArmClient(Node):
    """Publica trayectorias al topico directo de arm_controller (sin accion)."""

    def __init__(self):
        super().__init__('arm_client')
        self._pub = self.create_publisher(
            JointTrajectory,
            '/arm_controller/joint_trajectory',
            10)

    def execute(self, traj_msg, timeout_sec=15.0):
        jt = traj_msg.joint_trajectory
        jt.header.stamp = self.get_clock().now().to_msg()
        self._pub.publish(jt)
        time.sleep(timeout_sec)
        return True


def main():
    rclpy.init()

    # Nodo para ejecutar trayectorias
    arm_client = ArmClient()
    exec_ = rclpy.executors.SingleThreadedExecutor()
    exec_.add_node(arm_client)
    spin_thread = threading.Thread(target=exec_.spin, daemon=True)
    spin_thread.start()

    # MoveItPy solo para planear
    share_moveit = get_package_share_directory(PKG_MOVEIT)
    share_desc   = get_package_share_directory(PKG_DESC)
    config_path  = os.path.join(share_moveit, 'config', ROBOT_NAME)
    urdf_path    = os.path.join(share_desc, 'urdf', 'robots', 'mycobot_280.urdf.xacro')

    moveit_config = (
        MoveItConfigsBuilder(ROBOT_NAME, package_name=PKG_MOVEIT)
        .robot_description(
            file_path=urdf_path,
            mappings={'use_gazebo': 'false', 'robot_name': ROBOT_NAME})
        .robot_description_semantic(
            file_path=os.path.join(config_path, f'{ROBOT_NAME}.srdf'))
        .joint_limits(
            file_path=os.path.join(config_path, 'joint_limits.yaml'))
        .robot_description_kinematics(
            file_path=os.path.join(config_path, 'kinematics.yaml'))
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )

    config = moveit_config.to_dict()
    if isinstance(config.get('planning_pipelines'), list):
        names   = config.pop('planning_pipelines')
        default = config.pop('default_planning_pipeline', names[0])
        config['planning_pipelines'] = {
            'pipeline_names':            names,
            'default_planning_pipeline': default,
        }
    config['plan_request_params'] = {
        'planning_pipeline':               'ompl',
        'planner_id':                      'RRTConnectkConfigDefault',
        'planning_time':                   5.0,
        'planning_attempts':               10,
        'max_velocity_scaling_factor':     1.0,
        'max_acceleration_scaling_factor': 1.0,
    }

    print('Conectando con MoveIt...')
    moveit = MoveItPy(node_name='mover_coords', config_dict=config)
    arm = moveit.get_planning_component('arm')
    print('Listo.')
    print(WORKSPACE)

    while True:
        try:
            raw = input('Coordenadas [x y z] en metros (q para salir): ').strip()
        except (EOFError, KeyboardInterrupt):
            break

        if raw.lower() in ('q', 'quit', 'salir', ''):
            break

        parts = raw.split()
        if len(parts) != 3:
            print('  Escribe exactamente 3 numeros: x y z')
            continue

        try:
            x, y, z = float(parts[0]), float(parts[1]), float(parts[2])
        except ValueError:
            print('  Valores no validos.')
            continue

        goal = PoseStamped()
        goal.header.frame_id    = FRAME_ID
        goal.pose.position.x    = x
        goal.pose.position.y    = y
        goal.pose.position.z    = z
        goal.pose.orientation.w = 1.0

        arm.set_start_state_to_current_state()
        arm.set_goal_state(pose_stamped_msg=goal, pose_link=TIP_LINK)

        print(f'  Planeando hacia ({x:.3f}, {y:.3f}, {z:.3f})...', end=' ', flush=True)
        plan = arm.plan()

        if not plan:
            print('Sin solucion IK. Prueba otra posicion dentro del workspace.')
            continue

        print('OK')
        traj_msg = plan.trajectory.get_robot_trajectory_msg()
        jt = traj_msg.joint_trajectory
        points = jt.points
        duration = points[-1].time_from_start.sec + \
                   points[-1].time_from_start.nanosec * 1e-9 if points else 2.0

        print(f'  Joints: {jt.joint_names}')
        print(f'  Puntos: {len(points)}')
        if points:
            p0 = [round(v, 3) for v in points[0].positions]
            pf = [round(v, 3) for v in points[-1].positions]
            print(f'  Inicio: {p0}')
            print(f'  Final:  {pf}')

        print(f'  Ejecutando ({duration:.1f}s)...', end=' ', flush=True)
        ok = arm_client.execute(traj_msg, timeout_sec=duration + 2.0)
        print(f'{"Listo" if ok else "FALLO"}.')
        print('Listo.')

    moveit.shutdown()
    exec_.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
