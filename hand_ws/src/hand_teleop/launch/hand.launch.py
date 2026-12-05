#!/usr/bin/env python3
"""
启动 Gazebo + 机械手模型 + 控制器。

运行：
    ros2 launch hand_teleop hand.launch.py
"""
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # 用 xacro 生成 URDF
    urdf = Command([
        FindExecutable(name='xacro'), ' ',
        PathJoinSubstitution([
            FindPackageShare('hand_teleop'), 'urdf', 'hand.urdf.xacro'
        ]),
    ])

    # 1. 启动 Gazebo（空世界）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('gazebo_ros'), 'launch', 'gazebo.launch.py'
            ]),
        ]),
    )

    # 2. 把机械手模型放进 Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'hand'],
        output='screen',
    )

    # 3. 发布 TF（robot_state_publisher）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        output='screen',
    )

    # 4. 加载关节状态广播器 + 手部位置控制器
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '-c', '/controller_manager'],
        output='screen',
    )
    hand_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['hand_controller', '-c', '/controller_manager'],
        output='screen',
    )

    # 等关节状态广播器起来后再加载手部控制器
    delay_hand_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[hand_controller_spawner],
        )
    )

    return LaunchDescription([
        gazebo,
        spawn_entity,
        robot_state_publisher,
        joint_state_broadcaster_spawner,
        delay_hand_controller,
    ])
