#!/usr/bin/env python3
"""
Test Launch File - End-effector 속도 명령 테스트용 런치 파일

[기능]
-------
이 런치 파일은 test_node를 실행하여 end-effector 속도 명령을 MoveIt Servo로 전송합니다.

[실행 파이프라인]
----------------
1. test_node 실행
   └─> /servo_node/delta_twist_cmds 토픽으로 TwistStamped 메시지 발행
   └─> MoveIt Servo가 자동으로 자코비안 계산 및 조인트 궤적 생성

2. (선택사항) servo.launch.py 포함
   └─> MoveIt Servo 노드 실행
   └─> 로봇 설명 파일 로드
   └─> 컨트롤러 설정

[데이터 흐름]
-------------
test_node → /servo_node/delta_twist_cmds (geometry_msgs/TwistStamped)
↓
MoveIt Servo (자코비안 계산: q_dot = J^(-1) * v_ee)
↓
/arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory)
↓
arm_controller → 실제 로봇 구동

[사용 예시]
-----------
# test_node만 실행 (servo.launch.py는 별도로 실행 필요)
ros2 launch vla_bridge_pkg test.launch.py

# servo.launch.py와 함께 실행
ros2 launch vla_bridge_pkg test.launch.py include_servo:=true

# 시뮬레이션 모드로 실행
ros2 launch vla_bridge_pkg test.launch.py include_servo:=true use_sim:=true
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

    # test_node 실행
    test_node = Node(
        package='vla_bridge_pkg',
        executable='test_node',
        name='test_node',
        output='screen',
        parameters=[],
    )
    ld.add_action(test_node)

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
