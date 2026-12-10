"""pose 컨테이너: 사람 포즈 → RBY1 팔/머리/손 목표 리타게팅."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 실행 인자 (hand_only:=true 면 팔/머리 고정, 손만 추종 / enable_hand:=false 면 손 명령 끔)
    hand_only_arg = DeclareLaunchArgument('hand_only', default_value='false')
    enable_hand_arg = DeclareLaunchArgument('enable_hand', default_value='true')

    # 리타게팅 설정 파일
    retarget_config = os.path.join(get_package_share_directory('vision_retarget'), 'config', 'retarget.yaml')

    # 리타게팅 노드
    retarget_node = Node(
        package='vision_retarget', executable='retarget_node', name='retarget_node', output='screen',
        parameters=[retarget_config, {
            'hand_only': ParameterValue(LaunchConfiguration('hand_only'), value_type=bool),
            'enable_hand': ParameterValue(LaunchConfiguration('enable_hand'), value_type=bool),
        }])

    return LaunchDescription([hand_only_arg, enable_hand_arg, retarget_node])
