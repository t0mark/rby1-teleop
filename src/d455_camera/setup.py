from setuptools import setup

package_name = 'd455_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='RealSense D455 head camera JPEG publisher (/rby1/camera/color/*)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'd455_camera = d455_camera.camera_node:main',
        ],
    },
)
