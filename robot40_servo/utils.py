#!/usr/bin/env python3
"""Utility functions for MoveIt Servo interface."""

import numpy as np
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose, Quaternion, Point


def quaternion_to_rotation(q: Quaternion) -> Rotation:
    """Convert geometry_msgs Quaternion to scipy Rotation.
    
    Args:
        q: Quaternion message
        
    Returns:
        Scipy Rotation object
    """
    return Rotation.from_quat([q.x, q.y, q.z, q.w])


def rotation_to_quaternion(r: Rotation) -> Quaternion:
    """Convert scipy Rotation to geometry_msgs Quaternion.
    
    Args:
        r: Scipy Rotation object
        
    Returns:
        Quaternion message
    """
    quat = r.as_quat()
    q = Quaternion()
    q.x = float(quat[0])
    q.y = float(quat[1])
    q.z = float(quat[2])
    q.w = float(quat[3])
    return q


def compute_pose_error(current_pose: Pose, target_pose: Pose):
    """Compute position and orientation error between two poses.
    
    Args:
        current_pose: Current end-effector pose
        target_pose: Desired target pose
        
    Returns:
        tuple: (position_error, orientation_error)
            - position_error: numpy array [dx, dy, dz]
            - orientation_error: rotation vector (axis-angle)
    """
    # Position error
    pos_error = np.array([
        target_pose.position.x - current_pose.position.x,
        target_pose.position.y - current_pose.position.y,
        target_pose.position.z - current_pose.position.z
    ])
    
    # Orientation error
    r_current = quaternion_to_rotation(current_pose.orientation)
    r_target = quaternion_to_rotation(target_pose.orientation)
    r_error = r_target * r_current.inv()
    ori_error = r_error.as_rotvec()
    
    return pos_error, ori_error


def clamp_velocity(velocity: np.ndarray, max_vel: float) -> np.ndarray:
    """Clamp velocity vector to maximum magnitude.
    
    Args:
        velocity: Velocity vector
        max_vel: Maximum allowed velocity magnitude
        
    Returns:
        Clamped velocity vector
    """
    magnitude = np.linalg.norm(velocity)
    if magnitude > max_vel:
        return velocity * (max_vel / magnitude)
    return velocity


def create_pose(x: float, y: float, z: float, 
                qx: float, qy: float, qz: float, qw: float) -> Pose:
    """Create a Pose message from position and quaternion.
    
    Args:
        x, y, z: Position coordinates
        qx, qy, qz, qw: Quaternion components
        
    Returns:
        Pose message
    """
    pose = Pose()
    pose.position.x = x
    pose.position.y = y
    pose.position.z = z
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def pose_distance(pose1: Pose, pose2: Pose) -> tuple:
    """Compute distance between two poses.
    
    Args:
        pose1: First pose
        pose2: Second pose
        
    Returns:
        tuple: (position_distance, orientation_distance)
            - position_distance: Euclidean distance in meters
            - orientation_distance: Angular distance in radians
    """
    # Position distance
    dx = pose2.position.x - pose1.position.x
    dy = pose2.position.y - pose1.position.y
    dz = pose2.position.z - pose1.position.z
    pos_dist = np.sqrt(dx**2 + dy**2 + dz**2)
    
    # Orientation distance
    r1 = quaternion_to_rotation(pose1.orientation)
    r2 = quaternion_to_rotation(pose2.orientation)
    r_error = r2 * r1.inv()
    ori_dist = np.linalg.norm(r_error.as_rotvec())
    
    return pos_dist, ori_dist

class colours:
    GREEN = '\033[92m'
    YELLOW = '\033[93m'
    RED = '\033[91m'
    BLUE = '\033[94m'
    CYAN = '\033[96m'
    RESET = '\033[0m'