"""RBY1 로봇 모델 시각화: 로봇 측정 관절 상태 → robot_state_publisher(TF, rby1/ 접두사) + 카메라 기준 로봇 배치 정적 TF."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 로봇 배치 인자 (camera_link 기준 rby1/base 위치 [m], yaw [rad], 기본: 카메라 앞 2 m, 왼쪽 1 m, 카메라를 바라봄)
    placement_args = [
        DeclareLaunchArgument('robot_x', default_value='2.0'),
        DeclareLaunchArgument('robot_y', default_value='1.0'),
        DeclareLaunchArgument('robot_z', default_value='-1.0'),
        DeclareLaunchArgument('robot_yaw', default_value='3.14159'),
    ]

    # URDF 로드
    urdf_path = os.path.join(get_package_share_directory('rby1_description'), 'urdf', 'rby1_inspire.urdf')
    with open(urdf_path, 'r') as urdf_file:
        robot_description = urdf_file.read()

    # 로봇 몸/손 측정값 → URDF 관절 상태
    joint_state_node = Node(
        package='rby1_description', executable='robot_joint_state_node', name='robot_joint_state_node',
        output='screen')

    # 관절 상태 → 링크 TF (프레임 이름에 rby1/ 접두사, 카메라 쪽 TF 와 충돌 방지)
    robot_state_publisher = Node(
        package='robot_state_publisher', executable='robot_state_publisher', name='rby1_state_publisher',
        namespace='rby1', output='screen',
        parameters=[{'robot_description': robot_description, 'frame_prefix': 'rby1/'}])

    # 카메라 기준 로봇 배치
    placement_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='rby1_placement_tf', output='screen',
        arguments=['--x', LaunchConfiguration('robot_x'), '--y', LaunchConfiguration('robot_y'),
                   '--z', LaunchConfiguration('robot_z'), '--yaw', LaunchConfiguration('robot_yaw'),
                   '--frame-id', 'camera_link', '--child-frame-id', 'rby1/base'])

    return LaunchDescription(placement_args + [joint_state_node, robot_state_publisher, placement_tf])
