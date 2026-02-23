#!/usr/bin/env python3

import os
import yaml
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    robot_description_content = Command([
        'xacro ', 
        PathJoinSubstitution([
            FindPackageShare('robot40_right_ur5_moveit_config'),
            'config',
            'robot40.urdf.xacro'
        ])
    ])
    robot_description = {"robot_description": robot_description_content}
    
    srdf_path = os.path.join(
        get_package_share_directory('robot40_right_ur5_moveit_config'),
        'config',
        'robot40.srdf'
    )
    with open(srdf_path, 'r') as file:
        robot_description_semantic_content = file.read()
    
    robot_description_semantic = {
        "robot_description_semantic": robot_description_semantic_content
    }
    
    kinematics_yaml = load_yaml(
        "robot40_right_ur5_moveit_config",
        "config/kinematics.yaml"
    )
    
    servo_yaml = load_yaml("robot40_servo", "config/servo_config.yaml")
    
    servo_params = None
    if servo_yaml and "servo_pose_tracking" in servo_yaml and "ros__parameters" in servo_yaml["servo_pose_tracking"]:
        servo_params = servo_yaml["servo_pose_tracking"]["ros__parameters"]
    elif servo_yaml:
        servo_params = {"moveit_servo": servo_yaml}
    else:
        servo_yaml = load_yaml("robot40_teleop", "config/moveit_servo_config.yaml")
        servo_params = {"moveit_servo": servo_yaml}
    
    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        name="servo_node",
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
        ],
        output="screen",
    )
    
    servo_interface_node = Node(
        package="robot40_servo",
        executable="servo_pose_node",
        name="servo_pose_interface",
        parameters=[
            {"ee_frame": "right_arm_tool0"},
            {"planning_frame": "base_link"},
            {"control_rate": 100.0},            
            {"kp_linear": 2.5},
            {"ki_linear": 0.0},
            {"kd_linear": 0.0},
            {"min_linear_vel": 0.051},
            {"max_linear_vel": 3.0},
            {"max_angular_vel": 4.0},
            {"kp_angular": 0.5},
            {"ki_angular": 0.0},
            {"kd_angular": 0.4},
            {"position_tolerance": 0.005},   
            {"orientation_tolerance": 0.05},
            {"velocity_filter_alpha": 0.8},
            {"servo_controller_name": "forward_position_controller"},
        ],
        output="screen",
    )
    
    return LaunchDescription([
        servo_node,
        servo_interface_node,
    ])