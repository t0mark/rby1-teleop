"""로봇 PC 드라이버 일괄 실행: rby1 본체(/rby1/*), Inspire 손(/rby1/hand/*), D455 카메라(/rby1/camera/color/*).

노드는 상대 이름을 쓰고, 여기서 namespace(기본 rby1)를 준다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 실행 인자: 손·카메라 드라이버 사용 여부
    hand_argument = DeclareLaunchArgument('hand', default_value='true')
    camera_argument = DeclareLaunchArgument('camera', default_value='true')
    # 모든 노드의 이름 공간
    namespace_argument = DeclareLaunchArgument('namespace', default_value='rby1')
    namespace = LaunchConfiguration('namespace')

    # 로봇 본체 드라이버
    rby1_driver_node = Node(package='rby1_driver', executable='rby1_driver', name='rby1_driver',
                            namespace=namespace, output='screen', emulate_tty=True)

    # Inspire 손 드라이버
    inspire_driver_node = Node(package='inspire_driver', executable='inspire_driver', name='inspire_driver',
                               namespace=namespace, output='screen', emulate_tty=True,
                               condition=IfCondition(LaunchConfiguration('hand')))

    # D455 머리 카메라
    d455_camera_node = Node(package='d455_camera', executable='d455_camera', name='d455_camera',
                            namespace=namespace, output='screen', emulate_tty=True,
                            condition=IfCondition(LaunchConfiguration('camera')))

    return LaunchDescription([hand_argument, camera_argument, namespace_argument,
                              rby1_driver_node, inspire_driver_node, d455_camera_node])
