"""RBY1 로봇 모델 시각화: 로봇 관절 상태 → robot_state_publisher(TF, rby1/ 접두사) + 로봇 옆 사람 몸통 좌표계(human) 배치 정적 TF."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 사람 배치 인자 (rby1/base 기준 사람 어깨 중앙 위치 [m], 기본: ready 자세 로봇 어깨 높이, 로봇 왼쪽 1 m)
    placement_args = [
        DeclareLaunchArgument('human_x', default_value='0.13'),
        DeclareLaunchArgument('human_y', default_value='1.0'),
        DeclareLaunchArgument('human_z', default_value='1.28'),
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
        remappings=[('joint_states', '/rby1/viz/joint_states')],
        parameters=[{'robot_description': robot_description, 'frame_prefix': 'rby1/'}])

    # 사람 몸통 좌표계를 로봇 base 와 같은 축 방향으로 옆에 배치 (어깨 중앙 높이 맞춤)
    placement_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', name='human_placement_tf', output='screen',
        arguments=['--x', LaunchConfiguration('human_x'), '--y', LaunchConfiguration('human_y'),
                   '--z', LaunchConfiguration('human_z'),
                   '--frame-id', 'rby1/base', '--child-frame-id', 'human'])

    return LaunchDescription(placement_args + [joint_state_node, robot_state_publisher, placement_tf])
