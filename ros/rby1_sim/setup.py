from glob import glob

from setuptools import setup

package_name = 'rby1_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/mjcf', glob('mjcf/*.xml')),
        ('share/' + package_name + '/mjcf/meshes', glob('mjcf/meshes/*.stl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='MuJoCo RB-Y1 (Inspire hands) simulation with table and blocks',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'sim_node = rby1_sim.sim_node:main',
            'build_mjcf = rby1_sim.build_mjcf:main',
        ],
    },
)
