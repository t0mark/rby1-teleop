from glob import glob

from setuptools import setup

package_name = 'pose_estimation'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='WiLoR hand / Multi-HMR whole-body pose estimation and visualization nodes',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pose_node = pose_estimation.pose_node:main',
            'viz_node = pose_estimation.viz_node:main',
        ],
    },
)
