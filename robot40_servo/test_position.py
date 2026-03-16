import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
from robot40_servo.core_control import ServoClient
import math
import time

def get_distance(p1, p2):
    """Calculates Euclidean distance between two points (x, y, z)."""
    return math.sqrt(
        (p1.x - p2.x)**2 + 
        (p1.y - p2.y)**2 + 
        (p1.z - p2.z)**2
    )

def main():
    rclpy.init()
    node = Node("test_servo_client")
    node.servo = ServoClient(node)
    
    pub = node.create_publisher(PoseStamped, '/servo_pose_interface/target_pose', 10)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    
    # Give TF buffer time to fill
    time.sleep(1.0) 
    
    node.servo.set_state(True)

    try:
        # 1. Get current position to calculate relative target
        now = rclpy.time.Time()
        t = tf_buffer.lookup_transform('base_link', 'right_arm_tool0', now, rclpy.duration.Duration(seconds=1.0))
        
        target_pose = PoseStamped()
        target_pose.header.frame_id = 'base_link'
        target_pose.header.stamp = node.get_clock().now().to_msg()
        
        # target_pose.pose.position.x = t.transform.translation.x + 0.15
        # target_pose.pose.position.y = t.transform.translation.y - 0.15 
        # target_pose.pose.position.z = t.transform.translation.z + 0.15
        # target_pose.pose.orientation = t.transform.rotation

        # target_pose.pose.position.x = t.transform.translation.x - 0.15
        # target_pose.pose.position.y = t.transform.translation.y + 0.15 
        # target_pose.pose.position.z = t.transform.translation.z - 0.15
        # target_pose.pose.orientation = t.transform.rotation

        target_pose.pose.position.x = t.transform.translation.x - 0.05
        target_pose.pose.position.y = t.transform.translation.y + 0.05
        target_pose.pose.position.z = t.transform.translation.z - 0.05
        target_pose.pose.orientation = t.transform.rotation
        
        # 2. Send the command
        pub.publish(target_pose)
        node.get_logger().info("Command sent! Monitoring progress...")

        # 3. Monitoring Loop
        tolerance = 0.001
        reached_goal = False
        timeout = 10.0    # Stop trying after 10 seconds
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
            
            try:
                # Get current position
                current_tf = tf_buffer.lookup_transform('base_link', 'right_arm_tool0', rclpy.time.Time())
                curr_pos = current_tf.transform.translation
                
                # Calculate distance to target
                dist = get_distance(curr_pos, target_pose.pose.position)
                
                node.get_logger().info(f"Distance to goal: {dist:.3f}m", throttle_duration_sec=0.5)

                if dist < tolerance:
                    node.get_logger().info("Goal reached!")
                    reached_goal = True
                    break
                    
            except Exception:
                continue # Wait for next TF update

        if not reached_goal:
            node.get_logger().warn("Timed out before reaching goal.")

    except Exception as e:
        node.get_logger().error(f"Error: {e}")
    
    # 4. Cleanup
    node.servo.set_state(False)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()