#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from robot40_servo.core_control import ServoClient
import time

def main():
    # initialise publishers, start the servo 
    rclpy.init()
    node = Node("grab2_pose_client")
    node.servo = ServoClient(node)

    pub = node.create_publisher(PoseStamped, '/servo_pose_interface/target_pose', 10)
    node.servo.set_state(True)

    node.get_logger().info("Waiting 2 seconds for ROS networking to connect...")
    
    start_wait = time.time()
    while time.time() - start_wait < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    # create the desired pose
    pose = PoseStamped()
    pose.header.frame_id = 'base_link' 
    pose.header.stamp = node.get_clock().now().to_msg()
    
    pose.pose.position.x = 0.341
    pose.pose.position.y = -0.003
    pose.pose.position.z = 1.126
    
    pose.pose.orientation.x = 0.511
    pose.pose.orientation.y = 0.510
    pose.pose.orientation.z = 0.497
    pose.pose.orientation.w = 0.481
    

    # pose.pose.position.x = 0.534
    # pose.pose.position.y = -0.075
    # pose.pose.position.z = 1.252
    
    # pose.pose.orientation.x = -0.703
    # pose.pose.orientation.y = 0.711
    # pose.pose.orientation.z = -0.011
    # pose.pose.orientation.w = 0.010

    # log
    node.get_logger().info(f"Pos: [{pose.pose.position.x}, {pose.pose.position.y}, {pose.pose.position.z}]")
    node.get_logger().info(f"Ori: [{pose.pose.orientation.x}, {pose.pose.orientation.y}, {pose.pose.orientation.z}, {pose.pose.orientation.w}]")
    
    pub.publish(pose)
    node.get_logger().info("Command sent!")
    
    # timeout
    start_wait = time.time()
    while time.time() - start_wait < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    node.servo.set_state(False)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
