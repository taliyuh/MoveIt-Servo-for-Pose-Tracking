#!/usr/bin/env python3

import os
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, PathJoinSubstitution, LaunchConfiguration
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError


def load_yaml(package_name, file_path):
    try:
        package_path = get_package_share_directory(package_name)
    except PackageNotFoundError:
        return None
    
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )
    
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
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
    )
    
    servo_interface_node = Node(
        package="robot40_servo",
        executable="servo_pose_node",
        name="servo_pose_interface",
        parameters=[
            {"use_sim_time": use_sim_time},
            {"control_rate": 100.0},
            {"auto_start": False},
            
            {"derivative_filter_alpha": 0.1}, 
            
            {"kp_x": 6.0},
            {"ki_x": 0.0},
            {"kd_x": 0.0},
        
            {"kp_y": 6.0},
            {"ki_y": 0.0},
            {"kd_y": 0.0},
        
            {"kp_z": 6.0},
            {"ki_z": 0.0},
            {"kd_z": 0.0},
            
            
            {"kp_angular": 2.0},
            {"ki_angular": 0.0}, 
            {"kd_angular": 0.0},
            
            # limits
            {"min_linear_vel": 0.0}, 
            {"min_angular_vel": 0.05},
            {"max_linear_vel": 0.3}, # tested up to 0.4
            {"max_angular_vel": 1.0}, # tested up to 1.0
            {"position_tolerance": 0.001},   
            {"orientation_tolerance": 0.005},
            {"max_linear_accel": 1.5},
            {"max_angular_accel": 1.0},
            {"servo_controller_name": "forward_velocity_controller"},
        ],
        output="screen",
    )
    
    return LaunchDescription([
        declare_use_sim_time,
        servo_node,
        servo_interface_node,
    ])