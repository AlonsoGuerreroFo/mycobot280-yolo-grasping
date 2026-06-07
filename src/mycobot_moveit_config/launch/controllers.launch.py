#!/usr/bin/env python3
"""
Launch minimo: RSP + controller_manager (mock_components) + arm_controller.
Sin move_group ni RViz — para usar con mover_coords.py.

Uso:
  Terminal 1:  ros2 launch mycobot_moveit_config controllers.launch.py
  Terminal 2:  ros2 run mycobot_system_tests sync_plan.py     (robot fisico)
  Terminal 3:  ros2 run mycobot_system_tests mover_coords.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_moveit = 'mycobot_moveit_config'
    pkg_desc   = 'mycobot_description'
    robot_name = 'mycobot_280'

    share_moveit = get_package_share_directory(pkg_moveit)
    share_desc   = get_package_share_directory(pkg_desc)
    urdf_path    = os.path.join(share_desc, 'urdf', 'robots', 'mycobot_280.urdf.xacro')
    ros2_controllers_yaml = os.path.join(
        share_moveit, 'config', robot_name, 'ros2_controllers.yaml')

    robot_description = ParameterValue(
        Command(['xacro ', urdf_path, ' use_gazebo:=false']),
        value_type=str,
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }],
    )

    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[ros2_controllers_yaml],
        remappings=[('/controller_manager/robot_description', '/robot_description')],
        output='screen',
    )

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/controller_manager'],
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '-c', '/controller_manager'],
    )

    load_arm_after_jsb = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    return LaunchDescription([
        robot_state_publisher,
        ros2_control_node,
        joint_state_broadcaster_spawner,
        load_arm_after_jsb,
    ])
