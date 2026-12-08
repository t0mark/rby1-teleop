"""utils 컨테이너: RealSense 컬러 영상 발행 + 포즈 시각화 + RBY1 로봇 모델(RViz)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    # 포즈 추정용 RealSense 컬러 영상만 사용 (/pose/camera/color/..., 로봇 시점 카메라와 구분)
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('realsense2_camera'), 'launch', 'rs_launch.py')),
        launch_arguments={
            'camera_namespace': 'pose',
            'rgb_camera.color_profile': '640,480,60',
            'enable_color': 'true',
            'enable_depth': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
        }.items())

    # 시각화 노드 (2D 오버레이 영상 + 3D 마커 발행)
    viz_node = Node(package='pose_estimation', executable='viz_node', name='viz_node', output='screen')

    # RBY1 로봇 모델 (로봇 측정 관절 상태 → TF)
    rby1_viz_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('rby1_description'), 'launch', 'rby1_viz.launch.py')))

    # RViz
    rviz_config = os.path.join(get_package_share_directory('pose_estimation'), 'rviz', 'pose_viz.rviz')
    rviz_node = Node(package='rviz2', executable='rviz2', name='rviz2', arguments=['-d', rviz_config], output='screen')

    return LaunchDescription([realsense_launch, viz_node, rby1_viz_launch, rviz_node])
