#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped

def main():
    rclpy.init()
    node = Node("grab2_pose_client")
    
    pub = node.create_publisher(PoseStamped, '/servo_pose_interface/target_pose', 10)
    
    node.get_logger().info("Waiting 2 seconds for ROS networking to connect...")
    
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)

    pose = PoseStamped()
    pose.header.frame_id = 'base_link' 
    pose.header.stamp = node.get_clock().now().to_msg()
    
    pose.pose.position.x = 0.523
    pose.pose.position.y = -0.119
    pose.pose.position.z = 1.177
    
    pose.pose.orientation.x = -0.702
    pose.pose.orientation.y = 0.712
    pose.pose.orientation.z = -0.010
    pose.pose.orientation.w = 0.10
    
    node.get_logger().info(f"Pos: [{pose.pose.position.x}, {pose.pose.position.y}, {pose.pose.position.z}]")
    node.get_logger().info(f"Ori: [{pose.pose.orientation.x}, {pose.pose.orientation.y}, {pose.pose.orientation.z}, {pose.pose.orientation.w}]")
    
    pub.publish(pose)
    node.get_logger().info("Command sent!")
    
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.1)
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass