#!/usr/bin/env python3

import sys
import copy
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint, RobotState
from shape_msgs.msg import SolidPrimitive

# Import the newly created API clients
from robot40_servo.core_control import ServoClient, GripperClient

class ServoMoveToTargetNode(Node):
    def __init__(self):
        super().__init__("servo_move_to_target_node")
        
        self.use_sim = self.get_parameter("use_sim_time").get_parameter_value().bool_value
        
        # MoveGroup Parameters
        self.planning_frame = "base_link"
        self.group_name = "right_arm"
        self.ee_link = "right_arm_tool0"
        self.planning_timeout = 30.0
        
        # Servo tolerance & timeout
        self.arrival_tolerance = 0.008 
        self.timeout = 20.0

        # Gripper definition
        self.gripper_open = -0.6
        self.gripper_close = 0.0

        # --- Poses ---
        self.pose_approach = Pose()
        self.pose_approach.position.x = 0.489
        self.pose_approach.position.y = 0.059
        self.pose_approach.position.z = 1.140
        self.pose_approach.orientation.x = 0.991
        self.pose_approach.orientation.y = -0.011
        self.pose_approach.orientation.z = 0.015
        self.pose_approach.orientation.w = 0.131

        self.pose_grab = Pose()
        self.pose_grab.position.x = 0.489
        self.pose_grab.position.y = 0.059
        self.pose_grab.position.z = 1.080
        self.pose_grab.orientation.x = 0.991
        self.pose_grab.orientation.y = -0.011
        self.pose_grab.orientation.z = 0.015
        self.pose_grab.orientation.w = 0.131

        self.pose_place = Pose()
        self.pose_place.position.x = 0.343
        self.pose_place.position.y = 0.173
        self.pose_place.position.z = 1.080
        self.pose_place.orientation.x = 0.991
        self.pose_place.orientation.y = -0.011
        self.pose_place.orientation.z = 0.015
        self.pose_place.orientation.w = 0.131

        # --- Instantiate MoveGroup Action Client ---
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.get_logger().info("Waiting for MoveGroup action server...")
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("MoveGroup action not available. Exiting.")
            sys.exit(1)

        # --- Instantiate Servo/Gripper APIs ---
        self.servo = ServoClient(self)
        self.gripper = GripperClient(self, use_sim=self.use_sim)

        self.servo_pub = self.create_publisher(PoseStamped, '/servo_pose_interface/target_pose', 10)

        self.get_logger().info("Servo Movement Node initialized.")

    def move_to_pose_movegroup(self, pose):
        """Standard MoveGroup motion for global planning to the approach pose."""
        self.get_logger().info("Planning approach via MoveGroup...")
        g = MoveGroup.Goal()
        g.request.group_name = self.group_name
        
        ps = PoseStamped()
        ps.header.frame_id = self.planning_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose = pose
        
        c = Constraints()
        pc = PositionConstraint()
        pc.header = ps.header
        pc.link_name = self.ee_link
        sph = SolidPrimitive()
        sph.type = SolidPrimitive.SPHERE
        sph.dimensions = [0.002] 
        pc.constraint_region.primitives = [sph]
        pc.constraint_region.primitive_poses = [ps.pose]
        c.position_constraints = [pc]
        
        oc = OrientationConstraint()
        oc.header = ps.header
        oc.link_name = self.ee_link
        oc.orientation = ps.pose.orientation
        oc.absolute_x_axis_tolerance = 0.01
        oc.absolute_y_axis_tolerance = 0.01
        oc.absolute_z_axis_tolerance = 0.01
        oc.weight = 10.0
        c.orientation_constraints = [oc]
        
        g.request.goal_constraints = [c]
        g.request.allowed_planning_time = self.planning_timeout
        g.request.num_planning_attempts = 5
        g.request.max_velocity_scaling_factor = 0.3
        g.request.max_acceleration_scaling_factor = 0.3
        
        g.request.start_state = RobotState()
        g.request.start_state.is_diff = True
        
        future = self.client.send_goal_async(g)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.planning_timeout)
        
        goal_handle = future.result()
        if not goal_handle.accepted:
            raise RuntimeError("MoveGroup rejected goal")
        
        res_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_future, timeout_sec=self.planning_timeout*2)
        
        result = res_future.result().result
        if result.error_code.val != 1:
            raise RuntimeError(f"MoveGroup failed: {result.error_code.val}")
        
        self.get_logger().info("Approach pose reached via MoveGroup.")

    def publish_and_wait(self, pose, tolerance=0.008, wait_time=10.0):
        ps = PoseStamped()
        ps.header.frame_id = self.planning_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose = pose
        
        self.get_logger().info(f"Pos: [{pose.position.x}, {pose.position.y}, {pose.position.z}]")
        self.get_logger().info(f"Ori: [{pose.orientation.x}, {pose.orientation.y}, {pose.orientation.z}, {pose.orientation.w}]")
        
        self.servo_pub.publish(ps)
        self.get_logger().info("Command sent!")
        
        start_wait = time.time()
        while time.time() - start_wait < wait_time:
            try:
                t = self.servo.tf_buffer.lookup_transform(
                    self.planning_frame, self.ee_link, rclpy.time.Time()
                )
                dx = pose.position.x - t.transform.translation.x
                dy = pose.position.y - t.transform.translation.y
                dz = pose.position.z - t.transform.translation.z
                distance = (dx**2 + dy**2 + dz**2)**0.5
                if distance < tolerance:
                    self.get_logger().info(f"Target reached! (Error: {distance:.4f}m)")
                    time.sleep(0.5)
                    break
            except Exception:
                pass
            rclpy.spin_once(self, timeout_sec=0.1)

    def run_sequence(self):
        try:
            self.get_logger().info("--- STARTING SEQUENCE ---")
            
            # 1. Approach using Standard MoveGroup Planner FIRST
            self.move_to_pose_movegroup(self.pose_approach)

            # 2. Activate Servo via API ONLY AFTER MoveGroup finishes
            self.get_logger().info("Enabling Servo Control...")
            self.servo.set_state(True)
            
            self.get_logger().info("Waiting 2 seconds for ROS networking to connect...")
            start_wait = time.time()
            while time.time() - start_wait < 2.0:
                rclpy.spin_once(self, timeout_sec=0.1)
            
            # 3. Open Gripper & Lower to Grab
            self.gripper.control_gripper(self.gripper_open)
            self.publish_and_wait(self.pose_grab, tolerance=self.arrival_tolerance, wait_time=self.timeout)

            # 4. Close & Retract
            self.gripper.control_gripper(self.gripper_close)
            approach_grab = copy.deepcopy(self.pose_grab)
            approach_grab.position.z += 0.06
            self.publish_and_wait(approach_grab, tolerance=self.arrival_tolerance, wait_time=self.timeout)

            # 5. Approach Place
            approach_place = copy.deepcopy(self.pose_place)
            approach_place.position.z += 0.06
            self.publish_and_wait(approach_place, tolerance=self.arrival_tolerance, wait_time=self.timeout)

            # 6. Place & Release
            self.publish_and_wait(self.pose_place, tolerance=self.arrival_tolerance, wait_time=self.timeout)
            self.gripper.control_gripper(self.gripper_open)

            # 7. Final Retract
            self.publish_and_wait(approach_place, tolerance=self.arrival_tolerance, wait_time=self.timeout)
            
            self.get_logger().info("--- SEQUENCE COMPLETE ---")
            
        except Exception as e:
            self.get_logger().error(f"Sequence aborted: {e}")
        finally:
            # Safely deactivate Servo via API
            self.get_logger().info("Disabling Servo Control...")
            self.servo.set_state(False)

def main(args=None):
    rclpy.init(args=args)
    node = ServoMoveToTargetNode()
    
    # Run the sequence
    node.run_sequence()
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()