#!/usr/bin/env python3
"""
Launch completo para grasping con myCobot 280 + Astra + YOLO + Behavior Tree.

Prerrequisitos (sourcear en orden antes de correr):
  source ~/ros2WS/myCobot_280-M5/install/setup.bash
  source ~/ros2WS/YOLO/install/setup.bash
  source ~/ros2WS/mycobot_grasping/install/setup.bash

Uso:
  ros2 launch mycobot_bt grasping_tree.launch.py

Argumentos opcionales:
  use_rviz:=true/false   (default: true)
  start_delay_sec:=20.0  (tiempo de espera antes del primer tick del BT)
  target_class:=apple    (clase YOLO a buscar)
"""
import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory

_YOLO11_MODEL = '/home/alonso/robotec_ws/yolo11n-seg.pt'
_YOLOE_MODEL  = '/home/alonso/robotec_ws/yoloe-11s-seg.pt'

# TF LIDAR → robot (calibrar según montaje físico real)
# Ajusta x, y, z, yaw para que coincida con donde montaste el S3.
# Convención: frame 'laser' relativo a 'base_link'.
#   x  = distancia frente (+) / atrás (-) del robot en metros
#   y  = distancia izquierda (+) / derecha (-) del robot en metros
#   z  = altura del LIDAR sobre la base del robot en metros
#   yaw= rotación del LIDAR sobre eje Z (rad). 0 = el frente del LIDAR apunta en +X del robot.
_LIDAR_TF = dict(x='0.015', y='-0.48', z='0.04', yaw='-1.5708')
# yaw=-π/2: flecha apunta hacia robot (+Y base_link) pero con inverted=True
# el scan queda espejado → compensar con -π/2 en lugar de +π/2.


def _astra_yolo_launch(context, *args, **kwargs):
    """Resuelve model_path y vocab_classes según yolo_model y construye el include."""
    yolo_model  = LaunchConfiguration('yolo_model').perform(context)
    yoloe_vocab = LaunchConfiguration('yoloe_vocab').perform(context)

    if yolo_model == 'yoloe':
        model_path    = _YOLOE_MODEL
        vocab_classes = yoloe_vocab
    else:  # 'yolo11' u otro valor → modo estándar
        model_path    = _YOLO11_MODEL
        vocab_classes = ''

    return [TimerAction(
        period=3.0,
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([
                    FindPackageShare('stereo_yolo'),
                    'launch',
                    'astra_yolo.launch.py',
                ])
            ]),
            launch_arguments={
                'model_path':    model_path,
                'vocab_classes': vocab_classes,
            }.items(),
        )]
    )]


def generate_launch_description():

    use_rviz = LaunchConfiguration("use_rviz")
    start_delay_sec = LaunchConfiguration("start_delay_sec")

    declare_use_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="true",
        description="Lanzar RViz con MoveIt"
    )
    declare_start_delay = DeclareLaunchArgument(
        "start_delay_sec", default_value="20.0",
        description="Segundos de espera antes del primer tick del behavior tree"
    )
    declare_bt = DeclareLaunchArgument(
        "launch_bt", default_value="true",
        description="Lanzar el behavior tree junto con el stack (false = correrlo aparte)"
    )
    declare_yolo_model = DeclareLaunchArgument(
        "yolo_model", default_value="yolo11",
        description="Modelo YOLO a usar: 'yolo11' (COCO, por defecto) o 'yoloe' (vocabulario abierto)",
    )
    declare_yoloe_vocab = DeclareLaunchArgument(
        "yoloe_vocab", default_value="fork,apple,bottle,carrot",
        description="Clases en texto para modo YOLOE (ignorado si yolo_model:=yolo11)",
    )
    declare_target_class = DeclareLaunchArgument(
        "target_class", default_value="toy forklift",
        description="Clase que el behavior tree intentará agarrar",
    )
    declare_use_http_bridge = DeclareLaunchArgument(
        "use_http_bridge", default_value="true",
        description="true = arm_http_bridge.py (robot en Jetson); false = sync_plan.py (serial directo)",
    )

    # 0a. LIDAR driver (sllidar S3) + TF base_link → laser
    # Delay de 5s: deja que MoveIt y ros2_control terminen de cargar antes
    # de abrir el puerto serie a 1Mbps (evita contención USB al inicio).
    lidar_node = TimerAction(
        period=5.0,
        actions=[Node(
            package='sllidar_ros2',
            executable='sllidar_node',
            name='sllidar_node',
            parameters=[{
                'channel_type':     'serial',
                'serial_port':      '/dev/ttyUSB0',
                'serial_baudrate':  1000000,
                'frame_id':         'laser',
                'inverted':         True,
                'angle_compensate': True,
                'scan_mode':        'DenseBoost',
            }],
            output='screen',
        )]
    )

    # El S3 necesita que se llame a /start_motor para que el disco gire.
    # Sin esto el nodo arranca pero no publica /scan.
    lidar_start_motor = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['ros2', 'service', 'call', '/start_motor', 'std_srvs/srv/Empty'],
            output='screen',
        )]
    )

    lidar_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='lidar_static_tf',
        arguments=[
            '--x',     _LIDAR_TF['x'],
            '--y',     _LIDAR_TF['y'],
            '--z',     _LIDAR_TF['z'],
            '--yaw',   _LIDAR_TF['yaw'],
            '--pitch', '0',
            '--roll',  '0',
            '--frame-id',       'base_link',
            '--child-frame-id', 'laser',
        ],
        output='screen',
    )

    # 0b. TF estático cámara → robot
    # Medidas físicas: x=0.62m frente, y=-0.22m derecha, z=0.42m altura
    # Orientación (cámara invertida, inclinada 28° hacia abajo):
    #   roll  = -π  (cámara montada al revés — no cambiar)
    #   pitch = +0.4887 rad (+28°): con roll=±π + yaw=π, el signo del pitch
    #           se invierte al componer las rotaciones, por lo que hay que usar
    #           +0.4887 para que z_optical apunte hacia abajo (-28° de horizontal).
    #           Con -0.4887 el z_optical quedaba apuntando HACIA ARRIBA.
    #   yaw   = +π  (cámara montada al revés — no cambiar)
    #
    # Verificación: z_optical en base_link = [-0.883, 0, -0.469]
    #   → apunta hacia la zona de trabajo (−x) e inclinado 28° hacia abajo (−z) ✓
    camera_tf_node = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_static_tf',
        arguments=[
            '--x',     '0.615',
            '--y',     '-0.25',
            '--z',     '0.41',
            '--roll',  '0',
            '--pitch', '0.4887',
            '--yaw',   '3.1416',
            '--frame-id',       'base_link',
            '--child-frame-id', 'camera_link',
        ],
        output='screen',
    )

    # camera_depth_frame: idéntico a camera_link (el driver ya lo publica, pero
    # este publisher tiene prioridad y evita que el driver lo sobreescriba mal)
    camera_depth_frame_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_depth_frame_tf',
        arguments=[
            '0', '0', '0', '0', '0', '0',
            '--frame-id',       'camera_link',
            '--child-frame-id', 'camera_depth_frame',
        ],
        output='screen',
    )

    # camera_color_frame: mismo origen que camera_link (Astra Pro tiene
    # color y depth prácticamente alineados; ajustar si hay offset visible)
    camera_color_frame_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='camera_color_frame_tf',
        arguments=[
            '0', '0', '0', '0', '0', '0',
            '--frame-id',       'camera_link',
            '--child-frame-id', 'camera_color_frame',
        ],
        output='screen',
    )

    # 0c. robot_state_publisher de la cámara Astra (mesh visual en RViz)
    # Usa namespace /camera para no colisionar con /robot_description del myCobot.
    # RViz lee el mesh desde /camera/robot_description → display RobotModel.
    _bt_share = get_package_share_directory('mycobot_bt')
    _camera_urdf_path = os.path.join(_bt_share, 'urdf', 'astra_camera.urdf')
    with open(_camera_urdf_path, 'r') as _f:
        _camera_urdf = _f.read()

    camera_rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='camera_state_publisher',
        namespace='camera',
        parameters=[{'robot_description': _camera_urdf}],
        output='screen',
    )

    # 1. Stack MoveIt + ros2_control + RViz (de myCobot_280-M5)
    mycobot_moveit_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare("mycobot_moveit_config"),
                "launch",
                "real_robot.launch.py",
            ])
        ]),
        launch_arguments={"use_rviz": use_rviz}.items(),
    )

    # 2. Puente al robot fisico — elegido por use_http_bridge:=true|false
    sync_plan_node = Node(
        package="mycobot_system_tests",
        executable="sync_plan.py",
        name="sync_plan",
        output="screen",
        condition=UnlessCondition(LaunchConfiguration("use_http_bridge")),
    )
    arm_http_bridge_node = Node(
        package="mycobot_system_tests",
        executable="arm_http_bridge.py",
        name="arm_http_bridge",
        output="screen",
        condition=IfCondition(LaunchConfiguration("use_http_bridge")),
    )

    # 3. Camara + YOLO — modelo elegido por yolo_model:=yolo11|yoloe
    astra_yolo_launch = OpaqueFunction(function=_astra_yolo_launch)

    # 4. Action servers MoveIt (de mycobot_pose_action) — arrancan con delay
    set_pose_server = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="mycobot_pose_action",
                executable="set_pose_action_server",
                name="set_pose_action_server",
                output="screen",
            )
        ],
    )

    set_joints_server = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="mycobot_pose_action",
                executable="set_joints_action_server",
                name="set_joints_action_server",
                output="screen",
            )
        ],
    )

    # 4b. Controlador de parada de banda (arranca junto con los action servers)
    conveyor_stop_node = TimerAction(
        period=8.0,
        actions=[Node(
            package='mycobot_bt',
            executable='conveyor_stop_controller',
            name='conveyor_stop_controller',
            output='screen',
            parameters=[{
                'confirm_sec':      0.5,
                'max_gap_sec':      0.4,
                'rearm_delay_sec':  8.0,
                'roi_timeout_sec': 30.0,
                'target_class':     LaunchConfiguration('target_class'),
            }],
        )],
    )

    # 4c. Home position al arrancar — verifica conexión con arm_server en Jetson
    # Solo se envía si use_http_bridge:=true (robot en Jetson)
    home_pose_cmd = TimerAction(
        period=6.0,
        actions=[ExecuteProcess(
            cmd=[
                'python3', '-c',
                'import requests, sys\n'
                'try:\n'
                '    r = requests.post("http://10.42.0.1:8020/joints/rad",'
                ' json={"angles_rad":[0.0,0.0,0.0,0.0,0.0,0.0],"speed":30}, timeout=5)\n'
                '    print("[home] OK →", r.json())\n'
                'except Exception as e:\n'
                '    print("[home] ERROR:", e, file=sys.stderr)\n',
            ],
            output='screen',
            condition=IfCondition(LaunchConfiguration("use_http_bridge")),
        )]
    )

    # 5. Nodo del behavior tree — arranca al final (opcional)
    grasping_tree_node = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="mycobot_bt",
                executable="grasping_tree",
                name="mycobot_bt_grasping_tree",
                output="screen",
                condition=IfCondition(LaunchConfiguration("launch_bt")),
                parameters=[{
                    "start_delay_sec": start_delay_sec,
                    "target_class":    LaunchConfiguration("target_class"),
                }],
            )
        ],
    )

    return LaunchDescription([
        declare_use_rviz,
        declare_start_delay,
        declare_bt,
        declare_yolo_model,
        declare_yoloe_vocab,
        declare_target_class,
        declare_use_http_bridge,
        lidar_node,
        lidar_start_motor,
        lidar_tf_node,
        camera_tf_node,
        camera_depth_frame_tf,
        camera_color_frame_tf,
        camera_rsp_node,
        mycobot_moveit_launch,
        sync_plan_node,
        arm_http_bridge_node,
        astra_yolo_launch,
        set_pose_server,
        set_joints_server,
        conveyor_stop_node,
        home_pose_cmd,
        grasping_tree_node,
    ])
