from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot40_servo'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Bartłomiej Hryniewski',
    maintainer_email='bartlomiej.hryniewski@gmail.com',
    description='MoveIt Servo interface for pose-based end-effector control',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'servo_pose_node = robot40_servo.servo_pose_interface:main',
            'keyboard_teleop_node = robot40_servo.keyboard_teleop:main',
            'aruco_control_node = robot40_servo.aruco_control:main',
        ],
    },
)
