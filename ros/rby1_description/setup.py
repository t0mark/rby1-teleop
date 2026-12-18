from glob import glob

from setuptools import setup

package_name = 'rby1_description'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/urdf/inspire_hand', glob('urdf/inspire_hand/*.urdf') + glob('urdf/inspire_hand/*.txt')),
        ('share/' + package_name + '/urdf/inspire_hand/meshes/collision', glob('urdf/inspire_hand/meshes/collision/*')),
        ('share/' + package_name + '/urdf/inspire_hand/meshes/visual', glob('urdf/inspire_hand/meshes/visual/*')),
        ('share/' + package_name + '/meshes/rby1a', glob('meshes/rby1a/*.glb')),
        ('share/' + package_name + '/meshes/inspire_hand', glob('meshes/inspire_hand/*.glb')),
        ('share/' + package_name + '/meshes/d455', glob('meshes/d455/*.glb')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='RBY1 (Inspire hands) URDF, meshes and robot state visualization',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'robot_joint_state_node = rby1_description.robot_joint_state_node:main',
        ],
    },
)
