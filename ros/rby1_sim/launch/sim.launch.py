"""MuJoCo 시뮬레이션 노드 실행 (설정: config/sim.yaml)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory('rby1_sim'), 'config', 'sim.yaml')

    # 실행 인자: 설정 파일, 뷰어 표시
    config_argument = DeclareLaunchArgument('config', default_value=default_config)
    show_viewer_argument = DeclareLaunchArgument('show_viewer', default_value='true')

    # 시뮬 노드
    sim_node = Node(
        package='rby1_sim',
        executable='sim_node',
        name='sim_node',
        output='screen',
        emulate_tty=True,
        parameters=[LaunchConfiguration('config'), {'show_viewer': ParameterValue(LaunchConfiguration('show_viewer'), value_type=bool)}])

    return LaunchDescription([config_argument, show_viewer_argument, sim_node])
