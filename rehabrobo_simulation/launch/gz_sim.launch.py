#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, LogInfo
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    pkg = 'rehabrobo_simulation'
    pkg_share = FindPackageShare(package=pkg).find(pkg)

    # Use the source URDF during development so the ros2_control block is available
    urdf_path = os.path.expanduser('~/rehabrobo_ws/src/rehabrobo_simulation/urdf/model_gz.urdf')

    controllers_yaml = os.path.join(pkg_share, 'config', 'ros2_controllers.yaml')
    urdf_pub_script = os.path.join(pkg_share, 'scripts', 'publish_robot_description.py')
    gait_script = os.path.join(pkg_share, 'scripts', 'walk_gait.py')

    # 1) start gz sim (GUI true)
    gz_sim = ExecuteProcess(
        cmd=['ros2', 'launch', 'ros_gz_sim', 'gz_sim.launch.py', 'gui:=true'],
        output='screen'
    )

    # 2) publish /robot_description (transient_local) so anything listening can get the URDF
    urdf_publisher = ExecuteProcess(
        cmd=['python3', urdf_pub_script, urdf_path],
        output='screen'
    )

    # 3) start ros2_control_node (controller_manager) with your controllers YAML
    ros2_control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        name='ros2_control_node',
        output='screen',
        arguments=['--ros-args', '--params-file', controllers_yaml],
    )

    # 4) spawn the robot into gz - delay to allow gz to start
    spawn_robot = TimerAction(
        period=6.0,
        actions=[
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_sim', 'create', '--', '-file', urdf_path, '-name', 'rehabrobo_body', '-world', 'default'],
                output='screen'
            )
        ]
    )

    # 5) spawn controllers (delay to allow controller_manager to come up and receive robot_description)
    spawn_controllers = TimerAction(
        period=10.0,
        actions=[
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'joint_state_broadcaster', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'right_hip_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'right_knee_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'right_ankle_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'left_hip_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'left_knee_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
            ExecuteProcess(cmd=['ros2', 'run', 'controller_manager', 'spawner', 'left_ankle_position_controller', '--controller-manager', '/controller_manager'], output='screen'),
        ]
    )

    # 6) start the walk gait node after controllers expected to be running
    start_gait = TimerAction(
        period=12.0,
        actions=[
            ExecuteProcess(
                cmd=['python3', gait_script],
                output='screen'
            )
        ]
    )

    info = LogInfo(msg=['Launching Gazebo, controller_manager, spawning robot and controllers, then gait node.'])

    return LaunchDescription([
        info,
        gz_sim,
        urdf_publisher,
        ros2_control_node,
        spawn_robot,
        spawn_controllers,
        start_gait,
    ])
