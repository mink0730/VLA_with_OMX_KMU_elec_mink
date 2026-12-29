from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    ld = LaunchDescription()

    # Launch 인자 선언
    include_move_group = LaunchConfiguration('include_move_group')
    declare_include_move_group = DeclareLaunchArgument(
        'include_move_group',
        default_value='true',
        description='Include move_group.launch.py to start MoveIt MoveGroup node.'
    )
    ld.add_action(declare_include_move_group)

    use_sim = LaunchConfiguration('use_sim')
    declare_use_sim = DeclareLaunchArgument(
        'use_sim',
        default_value='true',
        description='Start robot in Gazebo simulation.'
    )
    ld.add_action(declare_use_sim)


    # joint_ctrl_node 실행 (JointTrajectory 발행)
    joint_ctrl_node = Node(
        package='vla_bridge_pkg',
        executable='joint_ctrl_node',
        name='joint_ctrl_node',
        output='screen',
        parameters=[],
    )
    ld.add_action(joint_ctrl_node)

    # (선택사항) move_group.launch.py 포함
    include_move_group_launch = IncludeLaunchDescription(
        PathJoinSubstitution([
            FindPackageShare('open_manipulator_x_moveit_config'),
            'launch',
            'move_group.launch.py'
        ]),
        launch_arguments={
            'use_sim': use_sim,
        }.items(),
        condition=IfCondition(include_move_group)
    )
    ld.add_action(include_move_group_launch)

    return ld
