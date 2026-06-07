#!/usr/bin/env python3
"""
Launch para controlar el myCobot 280 M5 REAL con MoveIt 2.

Basado en move_group.launch.py (que funciona) + RSP + ros2_control con
mock_components/GenericSystem para que MoveIt pueda ejecutar trayectorias.

Uso:
  Terminal 1:  ros2 launch mycobot_moveit_config real_robot.launch.py
  Terminal 2:  ros2 run mycobot_system_tests sync_plan.py   (solo para robot fisico)
"""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, OpaqueFunction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    package_name_moveit_config = 'mycobot_moveit_config'

    use_rviz = LaunchConfiguration('use_rviz')
    rviz_config_file = LaunchConfiguration('rviz_config_file')
    rviz_config_package = LaunchConfiguration('rviz_config_package')

    pkg_share_moveit_config_temp = FindPackageShare(package=package_name_moveit_config)

    declare_robot_name_cmd = DeclareLaunchArgument(
        name='robot_name',
        default_value='mycobot_280',
        description='Name of the robot to use')

    declare_use_rviz_cmd = DeclareLaunchArgument(
        name='use_rviz',
        default_value='true',
        description='Whether to start RViz')

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        name='rviz_config_file',
        default_value='move_group.rviz',
        description='RViz configuration file')

    declare_rviz_config_package_cmd = DeclareLaunchArgument(
        name='rviz_config_package',
        default_value=package_name_moveit_config,
        description='Package containing the RViz configuration file')

    def configure_setup(context):
        robot_name_str = LaunchConfiguration('robot_name').perform(context)
        pkg_share_moveit_config = pkg_share_moveit_config_temp.find(package_name_moveit_config)
        config_path = os.path.join(pkg_share_moveit_config, 'config', robot_name_str)

        joint_limits_file_path         = os.path.join(config_path, 'joint_limits.yaml')
        kinematics_file_path           = os.path.join(config_path, 'kinematics.yaml')
        moveit_controllers_file_path   = os.path.join(config_path, 'moveit_controllers.yaml')
        srdf_model_path                = os.path.join(config_path, f'{robot_name_str}.srdf')
        pilz_cartesian_limits_file_path = os.path.join(config_path, 'pilz_cartesian_limits.yaml')
        initial_positions_file_path    = os.path.join(config_path, 'initial_positions.yaml')
        ros2_controllers_yaml          = os.path.join(config_path, 'ros2_controllers.yaml')

        # Mismo MoveItConfigsBuilder que move_group.launch.py (probado y funciona)
        moveit_config = (
            MoveItConfigsBuilder(robot_name_str, package_name=package_name_moveit_config)
            .trajectory_execution(file_path=moveit_controllers_file_path)
            .robot_description_semantic(file_path=srdf_model_path)
            .joint_limits(file_path=joint_limits_file_path)
            .robot_description_kinematics(file_path=kinematics_file_path)
            .planning_pipelines(
                pipelines=["ompl", "pilz_industrial_motion_planner", "stomp"],
                default_planning_pipeline="ompl"
            )
            .planning_scene_monitor(
                publish_robot_description=False,
                publish_robot_description_semantic=True,
                publish_planning_scene=True,
            )
            .pilz_cartesian_limits(file_path=pilz_cartesian_limits_file_path)
            .to_moveit_configs()
        )

        move_group_capabilities = {"capabilities": "move_group/ExecuteTaskSolutionCapability"}

        # RSP: necesario sin Gazebo para publicar /robot_description
        robot_state_publisher = Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[
                moveit_config.robot_description,
                {'use_sim_time': False},
            ],
        )

        # controller_manager con mock_components (sin Gazebo)
        ros2_control_node = Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[
                moveit_config.robot_description,
                ros2_controllers_yaml,
            ],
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

        move_group = Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[
                moveit_config.to_dict(),
                {'use_sim_time': False},
                {'start_state': {'content': initial_positions_file_path}},
                move_group_capabilities,
                {'trajectory_execution.allowed_start_tolerance': 0.2},
            ],
        )

        rviz = Node(
            condition=IfCondition(use_rviz),
            package="rviz2",
            executable="rviz2",
            arguments=[
                "-d",
                [FindPackageShare(rviz_config_package), "/rviz/", rviz_config_file]
            ],
            output="screen",
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
                {'use_sim_time': False},
            ],
        )

        exit_event_handler = RegisterEventHandler(
            condition=IfCondition(use_rviz),
            event_handler=OnProcessExit(
                target_action=rviz,
                on_exit=EmitEvent(event=Shutdown(reason='rviz exited')),
            ),
        )

        return [
            robot_state_publisher,
            ros2_control_node,
            joint_state_broadcaster_spawner,
            load_arm_after_jsb,
            move_group,
            rviz,
            exit_event_handler,
        ]

    ld = LaunchDescription()
    ld.add_action(declare_robot_name_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_rviz_config_package_cmd)
    ld.add_action(OpaqueFunction(function=configure_setup))

    return ld
