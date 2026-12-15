"""로봇 PC 드라이버 일괄 실행: rby1 본체(/rby1/*), Inspire 손(/rby1/hand/*), D455 카메라(/rby1/camera/color/*)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 실행 인자: 손·카메라 드라이버 사용 여부
    hand_argument = DeclareLaunchArgument('hand', default_value='true')
    camera_argument = DeclareLaunchArgument('camera', default_value='true')

    # 로봇 본체 드라이버
    rby1_driver_node = Node(package='rby1_driver', executable='rby1_driver', name='rby1_driver',
                            output='screen', emulate_tty=True)

    # Inspire 손 드라이버
    inspire_driver_node = Node(package='inspire_driver', executable='inspire_driver', name='inspire_driver',
                               output='screen', emulate_tty=True, condition=IfCondition(LaunchConfiguration('hand')))

    # D455 머리 카메라
    d455_camera_node = Node(package='d455_camera', executable='d455_camera', name='d455_camera',
                            output='screen', emulate_tty=True, condition=IfCondition(LaunchConfiguration('camera')))

    return LaunchDescription([hand_argument, camera_argument, rby1_driver_node, inspire_driver_node, d455_camera_node])
