from glob import glob
from setuptools import find_packages, setup

package_name = 'mr_person'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.json')),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='emjdp',
    maintainer_email='seongho06@khu.ac.kr',
    description='아루코 + 사람 검출·재식별 + 2D 라이다 다리 다중센서 칼만 퓨전 추종 패키지.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'leg_detect_node = mr_person.leg_detect_node:main',
            'person_detect_node = mr_person.person_detect_node:main',
            'target_fusion_node = mr_person.target_fusion_node:main',
            'follow_ff_node = mr_person.follow_ff_node:main',
        ],
    },
)
