#!/usr/bin/env python3
"""Client API for interacting with the ServoPoseInterface and MoveIt."""

import time
import rclpy
import numpy as np
from geometry_msgs.msg import PoseStamped, Pose
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import SetBool
from custom_interfaces.srv import Rg6
from tf2_ros import Buffer, TransformListener


class ServoClient:
    def __init__(self, node, planning_frame="base_link", ee_link="right_arm_tool0"):
        """
        Initializes the Servo API.
        
        Args:
            node: The parent ROS 2 node (needed to create clients/publishers)
            planning_frame: The reference frame for poses
            ee_link: The end-effector link to track
        """
        self.node = node
        self.planning_frame = planning_frame
        self.ee_link = ee_link
        
        self.target_pose_pub = self.node.create_publisher(
            PoseStamped, "/servo_pose_interface/target_pose", 10
        )
        self.servo_enable_client = self.node.create_client(
            SetBool, "/servo_pose_interface/enable"
        )
        self.pause_client = self.node.create_client(
            SetBool, "/servo_pose_interface/pause_servo"
        )
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

    def set_state(self, enable: bool) -> bool:
        """Enables or disables the servo interface."""
        self.node.get_logger().info("Waiting for servo enable service...")
        if not self.servo_enable_client.wait_for_service(timeout_sec=5.0):
            self.node.get_logger().error("Servo service not available!")
            return False
            
        req = SetBool.Request()
        req.data = enable
        future = self.servo_enable_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        
        res = future.result()
        if res and res.success:
            self.node.get_logger().info(f"Servo {'enabled' if enable else 'disabled'} successfully.")
            return True
        else:
            self.node.get_logger().error(f"Failed to change servo state: {res.message if res else 'Unknown error'}")
            return False

    def pause(self, pause: bool) -> bool:
        """Pauses or resumes servoing without losing the controller."""
        if not self.pause_client.wait_for_service(timeout_sec=2.0):
            return False
        req = SetBool.Request()
        req.data = pause
        future = self.pause_client.call_async(req)
        rclpy.spin_until_future_complete(self.node, future)
        return future.result().success if future.result() else False

    def move_to_pose(self, pose: Pose, tolerance: float = 0.008, timeout: float = 20.0) -> bool:
        """
        Publishes the target pose and polls TF until the end-effector arrives.
        """
        ps = PoseStamped()
        ps.header.frame_id = self.planning_frame
        ps.header.stamp = self.node.get_clock().now().to_msg()
        ps.pose = pose
        
        self.target_pose_pub.publish(ps)
        self.node.get_logger().info("Target pose published. Waiting for arrival...")

        start_time = time.time()
        while rclpy.ok() and (time.time() - start_time) < timeout:
            try:
                t = self.tf_buffer.lookup_transform(
                    self.planning_frame, self.ee_link, rclpy.time.Time()
                )
                
                dx = pose.position.x - t.transform.translation.x
                dy = pose.position.y - t.transform.translation.y
                dz = pose.position.z - t.transform.translation.z
                distance = np.sqrt(dx**2 + dy**2 + dz**2)
                
                if distance < tolerance:
                    self.node.get_logger().info(f"Reached target! (Error: {distance:.4f}m)")
                    time.sleep(0.5)
                    return True
                    
            except Exception:
                pass
            
            rclpy.spin_once(self.node, timeout_sec=0.1)
            
        self.node.get_logger().warn("Move timed out!")
        return False

class GripperClient:
    def __init__(self, node, use_sim=False, gripper_topic="/gripper_controller/commands"):
        self.node = node
        self.use_sim = use_sim
        self.gripper_topic = gripper_topic

        if self.use_sim:
            self.gripper_pub = self.node.create_publisher(Float64MultiArray, self.gripper_topic, 10)
            self.gripper_client = None
            self.node.get_logger().info("Using gripper topic for simulation")
        else:
            self.gripper_client = self.node.create_client(Rg6, '/rg6_gripper/control_width')
            self.gripper_pub = None
            self.node.get_logger().info("Waiting for RG6 gripper service...")
            if not self.gripper_client.wait_for_service(timeout_sec=5.0):
                self.node.get_logger().warn("RG6 gripper service not available, gripper commands will fail")

    def control_gripper(self, position, wait_time=0.5):
        if self.use_sim:
            self.node.get_logger().info(f"Publishing gripper command (sim): {position:.3f}")
            msg = Float64MultiArray()
            msg.data = [float(position)]
            self.gripper_pub.publish(msg)
            time.sleep(wait_time)
        else:
            if not self.gripper_client or not self.gripper_client.service_is_ready():
                self.node.get_logger().error("Gripper service client not ready!")
                return
            width_mm = (-position) * (160.0 / 0.6)
            width_mm = max(0.0, min(160.0, width_mm))
            
            self.node.get_logger().info(f"Calling gripper service: {width_mm:.1f}mm")
            
            request = Rg6.Request()
            request.target_width = width_mm
            
            future = self.gripper_client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=7.0)
            
            if future.done() and future.result().success:
                self.node.get_logger().info(f"Gripper moved to {width_mm:.1f}mm successfully")
            else:
                self.node.get_logger().warn("Gripper service failed or timed out")
            
            time.sleep(wait_time)
