from setuptools import setup

package_name = 'inspire_driver'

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
    description='Inspire RH56E2 hand Modbus TCP driver exposing the /rby1/hand/* interface',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'inspire_driver = inspire_driver.hand_node:main',
        ],
    },
)
