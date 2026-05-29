#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg      = get_package_share_directory('warehouse_wall_follower')
    slam_pkg = get_package_share_directory('slam_toolbox')
    gz_pkg   = get_package_share_directory('ros_gz_sim')

    urdf_path   = os.path.join(pkg, 'urdf',   'warehouse_robot.urdf.xacro')
    world_path  = os.path.join(pkg, 'worlds', 'warehouse.sdf')
    bridge_path = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')
    nav2_path   = os.path.join(pkg, 'config', 'nav2_params.yaml')
    slam_path   = os.path.join(pkg, 'config', 'slam_params.yaml')
    rviz_path   = os.path.join(pkg, 'rviz',   'warehouse_amr.rviz')

    robot_description = {
        'robot_description': ParameterValue(
            Command(['xacro ', urdf_path]), value_type=str
        )
    }

    sim = {'use_sim_time': True}

    declare_use_rviz = DeclareLaunchArgument('use_rviz', default_value='true')
    use_rviz = LaunchConfiguration('use_rviz')

    # ── Gazebo ─────────────────────────────────────────────────────────
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gz_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r -v 2 ', world_path]}.items()
    )

    # ── robot_state_publisher ──────────────────────────────────────────
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[robot_description, sim],
        output='screen'
    )

    # ── Spawn robot (t+2s) ─────────────────────────────────────────────
    spawn = TimerAction(period=2.0, actions=[
        Node(
            package='ros_gz_sim', executable='create',
            arguments=[
                '-world', 'warehouse', '-topic', '/robot_description',
                '-name', 'warehouse_robot',
                '-x', '-12.0', '-y', '0.0', '-z', '0.10', '-Y', '0.0',
            ],
            output='screen'
        )
    ])

    # ── Bridge (t+4s) ──────────────────────────────────────────────────
    bridge = TimerAction(period=4.0, actions=[
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            name='ros_gz_bridge',
            parameters=[{'config_file': bridge_path, 'use_sim_time': True}],
            output='screen'
        )
    ])

    # ── Scan relay (t+4.5s) ────────────────────────────────────────────
    scan_relay = TimerAction(period=4.5, actions=[
        Node(
            package='warehouse_wall_follower', executable='scan_relay',
            name='scan_relay',
            parameters=[sim], output='screen'
        ),
        Node(
            package='warehouse_wall_follower', executable='odom_tf_publisher',
            name='odom_tf_publisher',
            parameters=[sim], output='screen'
        ),
    ])

    # ── SLAM (t+6s) ────────────────────────────────────────────────────
    slam = TimerAction(period=6.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_pkg, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'slam_params_file': slam_path,
            }.items()
        )
    ])

    # ── Nav2 nodes launched individually (t+8s) ────────────────────────
    # This avoids navigation_launch.py which force-includes docking_server
    nav2 = TimerAction(period=8.0, actions=[

        Node(package='nav2_controller',     executable='controller_server',
             name='controller_server',      output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_smoother',       executable='smoother_server',
             name='smoother_server',        output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_planner',        executable='planner_server',
             name='planner_server',         output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_behaviors',      executable='behavior_server',
             name='behavior_server',        output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_bt_navigator',   executable='bt_navigator',
             name='bt_navigator',           output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower',      output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother',      output='screen',
             parameters=[nav2_path, sim]),

        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'autostart': True,
                 'node_names': [
                     'controller_server',
                     'smoother_server',
                     'planner_server',
                     'behavior_server',
                     'bt_navigator',
                     'waypoint_follower',
                     'velocity_smoother',
                 ]
             }]),
    ])

    # ── RViz (t+7s) ────────────────────────────────────────────────────
    rviz = TimerAction(period=7.0, actions=[
        Node(
            package='rviz2', executable='rviz2',
            condition=IfCondition(use_rviz),
            parameters=[sim], output='screen'
        )
    ])

    # ── Mission controller (t+16s — after Nav2 activates) ──────────────
    mission = TimerAction(period=16.0, actions=[
        Node(
            package='warehouse_wall_follower', executable='mission_controller',
            name='mission_controller',
            parameters=[sim], output='screen'
        )
    ])

    return LaunchDescription([
        declare_use_rviz,
        LogInfo(msg='Warehouse AMR — SLAM + Nav2 (no docking) + Mission Controller'),
        gazebo, rsp, spawn, bridge, scan_relay, slam, nav2, rviz, mission,
    ])
