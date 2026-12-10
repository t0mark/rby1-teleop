from glob import glob

from setuptools import setup

package_name = 'vision_retarget'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='Retarget estimated human hand / body pose to RBY1 arm, head and Inspire hand targets',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'retarget_node = vision_retarget.retarget_node:main',
        ],
    },
)
