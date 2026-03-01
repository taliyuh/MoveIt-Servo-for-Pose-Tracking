#!/usr/bin/env python3
"""
Simple client to test ServoPoseInterface by sending a relative target pose.
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from scipy.spatial.transform import Rotation as R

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
        
        pose.pose.position.x = t.transform.translation.x
        pose.pose.position.y = t.transform.translation.y
        pose.pose.position.z = t.transform.translation.z
        
        current_quat = [
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w
        ]
        
        r_current = R.from_quat(current_quat)
        r_offset = R.from_euler('z', 15, degrees=True)
        
        r_target = r_current * r_offset
        
        new_quat = r_target.as_quat() # returns [x, y, z, w]
        pose.pose.orientation.x = new_quat[0]
        pose.pose.orientation.y = new_quat[1]
        pose.pose.orientation.z = new_quat[2]
        pose.pose.orientation.w = new_quat[3]
        
        node.get_logger().info("-" * 30)
        node.get_logger().info(f"Current Z: {t.transform.translation.z:.3f}")
        node.get_logger().info(f"Target Z:  {pose.pose.position.z:.3f}")
        node.get_logger().info("-" * 30)
        node.get_logger().info("-" * 40)
        node.get_logger().info("Sending safe 15-degree rotation on Z-axis...")
        node.get_logger().info(f"Target Z Pos: {pose.pose.position.z:.3f} (Unchanged)")
        node.get_logger().info("-" * 40)
        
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