from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robotics_pick_place'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sanket Sadashiv Hajare',
    maintainer_email='sankethajare90@gmail.com',
    description='ROS 2 pick-and-place orchestration for a simulated UR5e robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pick_place = robotics_pick_place.orchestrator_node:main',
        ],
    },
)