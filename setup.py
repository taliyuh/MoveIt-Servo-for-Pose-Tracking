from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'robot40_servo'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, package_name + '.scripts', package_name + '.tools'],
    package_dir={
        package_name: package_name,
        package_name + '.scripts': 'scripts',
        package_name + '.tools': 'tools'
    },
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
            # /scripts
            'aruco_control_node = robot40_servo.scripts.aruco_control:main',
            'keyboard_teleop_node = robot40_servo.scripts.keyboard_teleop:main',
            'lego1 = robot40_servo.scripts.lego1:main',
            # /tools
            'rotation_plot = robot40_servo.tools.rotation_plot:main',
            'servo_plot = robot40_servo.tools.servo_plot:main',
            'test_pose = robot40_servo.tools.test_pose:main',
            'test_position = robot40_servo.tools.test_position:main',
            'test_rotation = robot40_servo.tools.test_rotation:main',
        ],
    },
)
