from glob import glob

from setuptools import find_packages, setup

package_name = 'mr_gazebo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='emjdp',
    maintainer_email='seongho06@khu.ac.kr',
    description='Gazebo 집 월드와 로봇 모델, 브리지.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'initial_pose = mr_gazebo.initial_pose:main',
            'drive_map = mr_gazebo.drive_map:main',
            'grasp_init = mr_gazebo.grasp_init:main',
            'cmd_watchdog = mr_gazebo.cmd_watchdog:main',
        ],
    },
)
