import os
import sys
from glob import glob

from setuptools import find_packages, setup

package_name = 'piper'

python_version = f'{sys.version_info.major}.{sys.version_info.minor}'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name), ['SAFE_DISABLE.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'piper_single_ctrl = piper.piper_ctrl_single_node:main',
            'piper_read_slave_joint = piper.piper_read_slave_joint:main',
            'piper_safe_disable = piper.safe_disable_node:main',
            'piper_real_trajectory_bridge = '
            'piper.real_trajectory_bridge:main',
            'piper_servo_safety_bridge = '
            'piper.servo_safety_bridge:main',
            'aruco_visual_follower = '
            'piper.aruco_visual_follower:main',
            'piper_camera_collision_model = '
            'piper.camera_collision_model:main',
        ],
    },
)
