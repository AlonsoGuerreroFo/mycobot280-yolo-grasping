#!/usr/bin/env python3
"""
Launch mínimo para el demo de IK interactivo.
Arranca: robot_state_publisher + move_group + RViz (sin Gazebo, sin controladores reales).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    pkg_moveit   = 'mycobot_moveit_config'
    pkg_desc     = 'mycobot_description'
    robot_name   = 'mycobot_280'

    share_moveit = get_package_share_directory(pkg_moveit)
    share_desc   = get_package_share_directory(pkg_desc)
    config_path  = os.path.join(share_moveit, 'config', robot_name)
    urdf_path    = os.path.join(share_desc, 'urdf', 'robots', 'mycobot_280.urdf.xacro')

    # ── MoveIt config (sin Gazebo, sin controladores reales) ──────────────────
    moveit_config = (
        MoveItConfigsBuilder(robot_name, package_name=pkg_moveit)
        .robot_description_semantic(
            file_path=os.path.join(config_path, f'{robot_name}.srdf'))
        .joint_limits(
            file_path=os.path.join(config_path, 'joint_limits.yaml'))
        .robot_description_kinematics(
            file_path=os.path.join(config_path, 'kinematics.yaml'))
        .planning_pipelines(pipelines=['ompl'], default_planning_pipeline='ompl')
        .to_moveit_configs()
    )

    # ── Robot description (sin plugins de Gazebo) ────────────────────────────
    robot_description = ParameterValue(
        Command(['xacro ', urdf_path,
                 ' use_gazebo:=false',
                 ' robot_name:=', robot_name]),
        value_type=str
    )

    # ── Nodos ─────────────────────────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': False,
        }]
    )

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            moveit_config.to_dict(),
            {'use_sim_time': False},
            {'trajectory_execution.allowed_start_tolerance': 0.0},
            {'publish_planning_scene': True},
            {'publish_geometry_updates': True},
        ]
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='screen',
        arguments=['-d', os.path.join(share_moveit, 'rviz', 'move_group.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
            {'use_sim_time': False},
        ]
    )

    return LaunchDescription([
        robot_state_publisher,
        move_group,
        rviz,
    ])
