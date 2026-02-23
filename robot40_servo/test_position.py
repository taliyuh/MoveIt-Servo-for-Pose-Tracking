#!/usr/bin/env python3
"""
Simple client to test ServoPoseInterface by sending a relative target pose.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

def main():
    rclpy.init()
    node = Node("test_servo_client")
    
    pub = node.create_publisher(PoseStamped, '/servo_pose_interface/target_pose', 10)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    
    node.get_logger().info("Waiting 2 seconds for TF buffer and subscribers...")
    
    for _ in range(20):
        rclpy.spin_once(node, timeout_sec=0.1)

    try:
        t = tf_buffer.lookup_transform('base_link', 'right_arm_tool0', rclpy.time.Time())
        
        pose = PoseStamped()
        pose.header.frame_id = 'base_link'
        pose.header.stamp = node.get_clock().now().to_msg()
        
        # pose.pose.position.x = t.transform.translation.x + 0.15
        # pose.pose.position.y = t.transform.translation.y - 0.15 
        # pose.pose.position.z = t.transform.translation.z + 0.15
        # pose.pose.orientation = t.transform.rotation

        pose.pose.position.x = t.transform.translation.x - 0.15
        pose.pose.position.y = t.transform.translation.y + 0.15 
        pose.pose.position.z = t.transform.translation.z - 0.15
        pose.pose.orientation = t.transform.rotation
        
        node.get_logger().info("-" * 30)
        node.get_logger().info(f"Current Z: {t.transform.translation.z:.3f}")
        node.get_logger().info(f"Target Z:  {pose.pose.position.z:.3f}")
        node.get_logger().info("-" * 30)
        
        pub.publish(pose)
        node.get_logger().info("Command sent!")
        
    except Exception as e:
        node.get_logger().error(f"Failed to get transform. Aborting move. Error: {e}")
    
    for _ in range(5):
        rclpy.spin_once(node, timeout_sec=0.1)
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass