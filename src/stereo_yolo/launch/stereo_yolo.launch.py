from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('stereo_yolo')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([pkg, 'config', 'params.yaml']),
        description='Path to the stereo_yolo params YAML file',
    )

    model_arg = DeclareLaunchArgument(
        'model_path',
        default_value='/home/alonso/robotec_ws/yolo11n-seg.pt',
        description='Absolute path to the YOLO .pt model',
    )

    left_topic_arg = DeclareLaunchArgument(
        'left_topic',
        default_value='/stereo/left/image_rect_color',
        description='Left rectified color image topic',
    )

    right_topic_arg = DeclareLaunchArgument(
        'right_topic',
        default_value='/stereo/right/image_rect',
        description='Right rectified (grayscale) image topic',
    )

    stereo_yolo_node = Node(
        package='stereo_yolo',
        executable='stereo_yolo_node',
        name='stereo_yolo_node',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'model_path':   LaunchConfiguration('model_path'),
                'left_topic':   LaunchConfiguration('left_topic'),
                'right_topic':  LaunchConfiguration('right_topic'),
            },
        ],
    )

    return LaunchDescription([
        params_file_arg,
        model_arg,
        left_topic_arg,
        right_topic_arg,
        stereo_yolo_node,
    ])
