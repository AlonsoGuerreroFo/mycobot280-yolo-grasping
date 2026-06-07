from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction, ExecuteProcess


ASTRA_SERIAL = '18011010143'


def generate_launch_description():
    # Limpia instancias previas
    kill_old = ExecuteProcess(
        cmd=['bash', '-c', 'pkill -f astra_camera_node; sleep 1'],
        output='screen',
    )

    # Depth: astra_camera solo maneja el sensor OpenNI2 (sin UVC)
    depth_driver = TimerAction(
        period=1.5,
        actions=[Node(
            package='astra_camera',
            executable='astra_camera_node',
            name='astra_camera_node',
            output='screen',
            parameters=[{
                'serial_number':      ASTRA_SERIAL,
                'use_uvc_camera':     False,   # color va por usb_cam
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

    # Color: usb_cam accede a /dev/video2 via kernel uvcvideo (mucho más estable)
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
                'video_device':   '/dev/video2',
                'image_width':    640,
                'image_height':   480,
                'pixel_format':   'yuyv',
                'framerate':      30.0,
                'camera_name':    'astra_color',
                'camera_frame_id': 'camera_color_optical_frame',
                'io_method':      'mmap',
            }],
        )],
    )

    viewer_node = TimerAction(
        period=4.0,
        actions=[Node(
            package='stereo_yolo',
            executable='camera_viewer',
            name='camera_viewer',
            output='screen',
            parameters=[{
                'color_topic': '/color/image_raw',
                'depth_topic': '/depth/image_raw',
            }],
        )],
    )

    return LaunchDescription([kill_old, depth_driver, color_driver, viewer_node])
