from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition, UnlessCondition


ASTRA_SERIAL = '18011010143'

# COCO IDs usados en el proyecto
FILTERED_CLASSES = [2, 39, 42, 47, 51]   # car, bottle, fork, apple, carrot


def generate_launch_description():
    all_classes_arg = DeclareLaunchArgument(
        'all_classes',
        default_value='false',
        description='true = detectar todas las clases COCO; false = solo [car,bottle,fork,apple,carrot]',
    )
    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='/home/alonso/robotec_ws/yolo11n-seg.pt',
        description='Ruta al archivo .pt del modelo YOLO (yolo11n-seg o yoloe-11s-seg)',
    )
    vocab_classes_arg = DeclareLaunchArgument(
        'vocab_classes',
        default_value='',
        description='Clases en texto para modo YOLOE (ej: "fork,apple,bottle"). Vacío = modo YOLO11 estándar.',
    )
    kill_old = ExecuteProcess(
        cmd=['bash', '-c', 'pkill -f astra_camera_node; sleep 1'],
        output='screen',
    )

    depth_driver = TimerAction(
        period=1.5,
        actions=[Node(
            package='astra_camera',
            executable='astra_camera_node',
            name='astra_camera_node',
            output='screen',
            parameters=[{
                'serial_number':      ASTRA_SERIAL,
                'use_uvc_camera':     False,
                'enable_color':       False,
                'enable_depth':       True,
                'enable_ir':          False,
                'depth_registration': False,
                'depth_width':        640,
                'depth_height':       480,
                'depth_fps':          30,
            }],
        )],
    )

    color_driver = TimerAction(
        period=1.5,
        actions=[Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam_node',
            output='screen',
            remappings=[
                ('image_raw', '/color/image_raw'),
                ('camera_info', '/color/camera_info'),
            ],
            parameters=[{
                'video_device':    '/dev/video2',
                'image_width':     640,
                'image_height':    480,
                'pixel_format':    'yuyv',
                'framerate':       30.0,
                'camera_name':     'astra_color',
                'camera_frame_id': 'camera_color_optical_frame',
                'io_method':       'mmap',
            }],
        )],
    )

    _yolo_common = {
        'color_topic':      '/color/image_raw',
        'depth_topic':      '/depth/image_raw',
        'depth_info_topic': '/depth/camera_info',
        'model_path':       LaunchConfiguration('model_path'),
        'vocab_classes':    LaunchConfiguration('vocab_classes'),
        'confidence':       0.35,
        'sync_slop':        0.5,
        'min_depth':        0.3,
        'max_depth':        4.0,
    }

    # Nodo filtrado (all_classes:=false, por defecto)
    yolo_node = TimerAction(
        period=5.0,
        actions=[Node(
            package='stereo_yolo',
            executable='stereo_yolo_node',
            name='stereo_yolo_node',
            output='screen',
            condition=UnlessCondition(LaunchConfiguration('all_classes')),
            parameters=[{**_yolo_common, 'target_classes': FILTERED_CLASSES}],
        )],
    )

    # Nodo todas las clases (all_classes:=true)
    yolo_node_all = TimerAction(
        period=5.0,
        actions=[Node(
            package='stereo_yolo',
            executable='stereo_yolo_node',
            name='stereo_yolo_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('all_classes')),
            parameters=[{**_yolo_common, 'target_classes': [-1]}],
        )],
    )

    roi_node = TimerAction(
        period=6.0,
        actions=[Node(
            package='stereo_yolo',
            executable='conveyor_roi_node',
            name='conveyor_roi_node',
            output='screen',
            parameters=[{
                'roi_x':            220,   # ajustar a la zona real de la banda
                'roi_y':            160,
                'roi_w':            200,
                'roi_h':            160,
                'stability_frames': 10,    # ~333ms a 30fps
                'target_class':     '',    # '' = cualquier clase detectada
            }],
        )],
    )

    # Watchdog: empieza a los 12s para que las cámaras hayan tenido
    # tiempo de inicializar. Si depth o color dejan de publicar >10s,
    # mata y reinicia el driver correspondiente automáticamente.
    watchdog_node = TimerAction(
        period=12.0,
        actions=[Node(
            package='stereo_yolo',
            executable='camera_watchdog',
            name='camera_watchdog',
            output='screen',
            parameters=[{
                'timeout_sec':       10.0,
                'restart_delay_sec':  3.0,
                'check_period_sec':   5.0,
                'astra_serial':      ASTRA_SERIAL,
                'video_device':      '/dev/video2',
            }],
        )],
    )

    # Relay de imágenes para otras máquinas en la red (14 FPS, JPEG 50%, escala 0.5)
    relay_node = TimerAction(
        period=7.0,
        actions=[Node(
            package='stereo_yolo',
            executable='image_relay',
            name='image_relay_node',
            output='screen',
            parameters=[{
                'scale':   0.5,
                'quality': 50,
                'max_fps': 14,
            }],
        )],
    )

    return LaunchDescription([
        all_classes_arg,
        model_path_arg,
        vocab_classes_arg,
        kill_old,
        depth_driver,
        color_driver,
        yolo_node,
        yolo_node_all,
        roi_node,
        watchdog_node,
        relay_node,
    ])
