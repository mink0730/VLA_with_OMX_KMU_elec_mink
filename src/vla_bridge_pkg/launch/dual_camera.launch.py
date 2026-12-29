from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # 1. 패키지 경로 찾기
    rs_pkg_path = FindPackageShare('realsense2_camera').find('realsense2_camera')

    # 2. 첫 번째 카메라 (High) 설정
    launch_cam_high = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rs_pkg_path, '/launch/rs_launch.py']),
        launch_arguments={
            'camera_name': 'cam_high',      # 네임스페이스 설정
            'serial_no': ["'", LaunchConfiguration('high_serial'), "'"],
            'enable_pointcloud': 'false',   # 필요 시 true
            'enable_depth': 'false',  
            'rgb_camera.color_profile': '640,480,30'
        }.items(),
    )

    # 3. 두 번째 카메라 (Wrist) 설정
    launch_cam_wrist = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([rs_pkg_path, '/launch/rs_launch.py']),
        launch_arguments={
            'camera_name': 'cam_wrist',     # 네임스페이스 설정
            'serial_no': ["'", LaunchConfiguration('wrist_serial'), "'"],
            'enable_pointcloud': 'false',
            'enable_depth': 'false',
            'rgb_camera.color_profile': '640,480,30'
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('high_serial', description='Top-view RealSense 시리얼 번호'),
        DeclareLaunchArgument('wrist_serial', description='손목 RealSense 시리얼 번호'),
        launch_cam_high,
        launch_cam_wrist,
    ])