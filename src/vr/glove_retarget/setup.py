import os

from setuptools import find_packages, setup

package_name = 'glove_retarget'


def collect_data_files(source_dir):
    """source_dir 아래 모든 파일을 share/{패키지}/ 에 같은 폴더 구조로 설치하는 data_files 항목을 만든다."""
    data_files = []
    for directory, _, file_names in os.walk(source_dir):
        if file_names:
            data_files.append((os.path.join('share', package_name, directory), [os.path.join(directory, name) for name in file_names]))
    return data_files


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='airlab',
    description='Manus glove operator input: hand keypoints and Inspire hand finger retargeting to control targets',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'glove_node = glove_retarget.glove_main:main',
        ],
    },
)
