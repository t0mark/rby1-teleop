from glob import glob

from setuptools import setup

package_name = 'rby1_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='RB-Y1 gRPC driver exposing the /robot/hw/* hardware interface',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'rby1_driver = rby1_driver.driver_node:main',
        ],
    },
)
