#!/usr/bin/env python3
"""
Rebuild Launch File - Action Chunk Publisher Node 실행용 런치 파일

[기능]
-------
이 런치 파일은 chunk_pub_node를 실행하여 action_chunk (7x7)를 순차적으로 토픽으로 발행합니다.

[사용 예시]
-----------
# chunk_pub_node만 실행 (servo.launch.py는 별도로 실행 필요)
ros2 launch vla_bridge_pkg rebuild.launch.py

# servo.launch.py와 함께 실행
ros2 launch vla_bridge_pkg rebuild.launch.py include_servo:=true

# 시뮬레이션 모드로 실행
ros2 launch vla_bridge_pkg rebuild.launch.py include_servo:=true use_sim:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    # Launch 인자 선언
    include_servo = LaunchConfiguration('include_servo')
    declare_include_servo = DeclareLaunchArgument(
        'include_servo',
        default_value='true',
        description='Include servo.launch.py to start MoveIt Servo node.'
    )
    ld.add_action(declare_include_servo)

    use_sim = LaunchConfiguration('use_sim')
    declare_use_sim = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Start robot in Gazebo simulation.'
    )
    ld.add_action(declare_use_sim)


    # multi_ikuse_node 실행 (chunk_pub_node가 발행하는 /error_vector를 구독)
    multi_ikuse_node = Node(
        package='vla_bridge_pkg',
        executable='multi_ikuse_node',
        name='multi_ikuse_node',
        output='screen',
        parameters=[],
    )
    ld.add_action(multi_ikuse_node)

    # (선택사항) servo.launch.py 포함
    include_servo_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('open_manipulator_x_moveit_config'),
            'launch',
            'servo.launch.py'
        ]),
        launch_arguments={
            'use_sim': use_sim,
        }.items(),
        condition=IfCondition(include_servo)
    )
    ld.add_action(include_servo_launch)

    return ld
