from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'piper_takeaway_real_demo'


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'README_ZH.md']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ZhangYunwen',
    maintainer_email='1684193664@qq.com',
    description=(
        'Real PiPER D435 ArUco takeaway-bag pick, lift, and hold demo.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'takeaway_demo_coordinator = '
            'piper_takeaway_real_demo.coordinator:main',
            'takeaway_record_real_experiment = '
            'piper_takeaway_real_demo.real_bag_recorder:main',
            'takeaway_execute_on_ready = '
            'piper_takeaway_real_demo.ready_executor:main',
        ],
    },
)
