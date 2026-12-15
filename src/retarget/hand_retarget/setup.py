from glob import glob

from setuptools import setup

package_name = 'hand_retarget'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='Shared RH56E2 fingertip distance retargeting',
    license='Apache-2.0',
)
