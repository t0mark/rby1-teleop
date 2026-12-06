"""pose 컨테이너: WiLoR 손 + Multi-HMR 전신 포즈 추정 (한 프로세스)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # 실행 인자 (MANO 파일이 없으면 enable_hand:=false 로 손 추론 제외)
    enable_hand_arg = DeclareLaunchArgument('enable_hand', default_value='true')

    # 포즈 추정 노드
    pose_node = Node(
        package='pose_estimation', executable='pose_node', name='pose_node', output='screen',
        parameters=[{
            'enable_hand': ParameterValue(LaunchConfiguration('enable_hand'), value_type=bool),
        }])

    return LaunchDescription([enable_hand_arg, pose_node])
