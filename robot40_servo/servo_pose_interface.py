#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_srvs.srv import Trigger, SetBool
from controller_manager_msgs.srv import SwitchController
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
import numpy as np
from std_msgs.msg import Int8

from .utils import compute_pose_error, clamp_velocity, pose_distance


class ServoPoseInterface(Node):
    
    def __init__(self):
        super().__init__("servo_pose_interface")
        
        # all the parameters
        self.ee_frame = self.declare_parameter("ee_frame", "right_arm_tool0").value
        self.planning_frame = self.declare_parameter("planning_frame", "base_link").value
        self.control_rate = self.declare_parameter("control_rate", 20.0).value
        self.kp_x = self.declare_parameter("kp_x", 0.5).value
        self.ki_x = self.declare_parameter("ki_x", 0.0).value
        self.kd_x = self.declare_parameter("kd_x", 0.1).value
        self.kp_y = self.declare_parameter("kp_y", 0.5).value
        self.ki_y = self.declare_parameter("ki_y", 0.0).value
        self.kd_y = self.declare_parameter("kd_y", 0.1).value
        self.kp_z = self.declare_parameter("kp_z", 0.5).value
        self.ki_z = self.declare_parameter("ki_z", 0.0).value
        self.kd_z = self.declare_parameter("kd_z", 0.1).value
        self.kp_angular = self.declare_parameter("kp_angular", 0.5).value
        self.ki_angular = self.declare_parameter("ki_angular", 0.0).value
        self.kd_angular = self.declare_parameter("kd_angular", 0.05).value
        self.min_linear_vel = self.declare_parameter("min_linear_vel", 0.05).value
        self.max_linear_vel = self.declare_parameter("max_linear_vel", 0.3).value
        self.max_angular_vel = self.declare_parameter("max_angular_vel", 0.8).value
        self.pos_tol = self.declare_parameter("position_tolerance", 0.005).value
        self.ori_tol = self.declare_parameter("orientation_tolerance", 0.05).value
        self.integral_windup_limit = self.declare_parameter("integral_windup_limit", 0.1).value
        self.auto_start = self.declare_parameter("auto_start", True).value
        self.servo_controller_name = self.declare_parameter("servo_controller_name", "forward_velocity_controller").value
        self.vel_filter_alpha = self.declare_parameter("velocity_filter_alpha", 0.3).value
        
        # servo state
        self.target_pose = None
        self.servo_active = False
        self.control_timer = None
        self.was_at_target = False
        self.is_idle = True
        
        # pid state
        self.prev_pos_error = None
        self.prev_ori_error = None
        self.prev_time = None
        self.pos_error_integral = np.zeros(3)
        self.ori_error_integral = np.zeros(3)
        
        # low pass filter
        self.prev_linear_vel = np.zeros(3)
        self.prev_angular_vel = np.zeros(3)
        
        # servo debug
        self.current_servo_status = None
        self.prev_total_error = None
        self.error_increasing_count = 0
        self.max_divergence_count = 20

        # tf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # publisher
        self.twist_pub = self.create_publisher(
            TwistStamped, 
            "/servo_node/delta_twist_cmds", 
            1
        )
        
        # get target pose
        self.target_pose_sub = self.create_subscription(
            PoseStamped,
            "~/target_pose",
            self.set_target_pose,
            10
        )
        
        # startvice
        self.servo_control_service = self.create_service(
            SetBool,
            "~/enable",
            self.handle_servo_control
        )
        
        # servo diagnostics
        self.servo_status_sub = self.create_subscription(
            Int8,
            "/servo_node/status",
            self._servo_status_cb,
            10
        )
        
        # pauservo
        self.pause_service = self.create_service(
            SetBool,
            "~/pause_servo",
            self.handle_pause
        )
        
        self.paused = False
        
        # appropriate controller
        self.switch_client = self.create_client(
            SwitchController, 
            "/controller_manager/switch_controller"
        )
        self.servo_client = self.create_client(
            Trigger, 
            "/servo_node/start_servo"
        )
        
        self.get_logger().info("Servo pose interface initialized")

        if self.auto_start:
            self.get_logger().info("Starting servo group...")
            self.start_timer = self.create_timer(2.0, self.auto_start_servo)

    def _servo_status_cb(self, msg):
        self.current_servo_status = msg.data
        # these are changed in newer versions
        # source: /opt/ros/humble/include/moveit_servo/status_codes.h
        status_names = {
            -1: "INVALID",
            0: "NO_WARNING",
            1: "DECELERATE_FOR_APPROACHING_SINGULARITY",
            2: "HALT_FOR_SINGULARITY", 
            3: "DECELERATE_FOR_COLLISION ",
            4: "HALT_FOR_COLLISION",
            5: "JOINT_BOUND",
            6: "DECELERATE_FOR_LEAVING_SINGULARITY"
        }

        # if anything is wrong, then print error every 1sec
        if msg.data not in [0, 1]:
            status_name = status_names.get(msg.data, f"UNKNOWN({msg.data})")
            self.get_logger().warn(f"Servo status: {status_name}", throttle_duration_sec=1.0)

    def auto_start_servo(self):
        self.start_timer.cancel()
        if self.start_servo():
            self.get_logger().info("Auto-start successful")
        else:
            self.get_logger().error("Auto-start failed")

    # starting or stopping     
    def handle_servo_control(self, request, response):
        if request.data:
            success = self.start_servo()
            response.success = success
            response.message = "Servo started" if success else "Failed to start servo"
        else:
            success = self.stop_servo()
            response.success = success
            response.message = "Servo stopped" if success else "Failed to stop servo"
        return response

    # pausing logiv    
    def handle_pause(self, request, response):
        if request.data:
            self.paused = True
            if self.control_timer is not None:
                self.control_timer.cancel()
                self.control_timer = None
            self.get_logger().info("Servo PAUSED")
            response.success = True
            response.message = "Paused"
        else:
            self.paused = False
            self.get_logger().info("Servo RESUMED")
            if self.servo_active and self.control_timer is None:
                period = 1.0 / self.control_rate
                self.control_timer = self.create_timer(period, self._control_loop)
            response.success = True
            response.message = "Resumed"
        return response

    # ping test, switch controllers, run _on_switch_done 
    def start_servo(self) -> bool:
        if not self.switch_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Controller switch service not available")
            return False
        if not self.servo_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Servo start service not available")
            return False
        self.get_logger().info(f"Switching to {self.servo_controller_name}...")
        
        req = SwitchController.Request()
        req.deactivate_controllers = ["scaled_joint_trajectory_controller"]
        req.activate_controllers = [self.servo_controller_name]
        req.strictness = 1
        future = self.switch_client.call_async(req)
        future.add_done_callback(self._on_switch_done)
        return True

    # checks if switch was succesfull, then does _send_servo_start_req
    def _on_switch_done(self, future):
        try:
            res = future.result()
            if not res.ok:
                self.get_logger().error("Failed to switch controllers")
                return
            self.get_logger().info("Controllers switched. Starting Servo...")
            self._send_servo_start_req()
        except Exception as e:
            self.get_logger().error(f"Switch service call failed: {e}")

    # calls c++ node to start servo, then does _on_servo_start_done
    def _send_servo_start_req(self):
        req = Trigger.Request()
        future = self.servo_client.call_async(req)
        future.add_done_callback(self._on_servo_start_done)

    # checks if servo started, starts control loop timer
    def _on_servo_start_done(self, future):
        try:
            res = future.result()
            if not res.success:
                self.get_logger().error(f"Failed to start servo: {res.message}")
                return
            self.servo_active = True
            self.get_logger().info("Servo started successfully")
            if self.control_timer is None:
                period = 1.0 / self.control_rate
                self.control_timer = self.create_timer(period, self._control_loop)
        except Exception as e:
            self.get_logger().error(f"Servo start service call failed: {e}")

    # cancels control loop timer, clears the target, switches back controllers
    def stop_servo(self) -> bool:
        if self.control_timer is not None:
            self.control_timer.cancel()
            self.control_timer = None
            self.get_logger().info("Control timer cancelled")
        self.target_pose = None
        self.get_logger().info("Switching to trajectory controller...")
        req = SwitchController.Request()
        req.deactivate_controllers = [self.servo_controller_name]
        req.activate_controllers = ["scaled_joint_trajectory_controller"]
        req.strictness = 1
        future = self.switch_client.call_async(req)
        future.add_done_callback(self._on_stop_done)
        return True

    # checks if stopping was successfull
    def _on_stop_done(self, future):
        try:
            res = future.result()
            if res.ok:
                self.servo_active = False
                self.get_logger().info("Servo stopped")
            else:
                self.get_logger().error("Failed to switch controllers back")
        except Exception as e:
             self.get_logger().error(f"Stop service failed: {e}")

    # target pose callback, resets all pid state, logs new target
    def set_target_pose(self, pose: PoseStamped):
        if not self.servo_active:
            self.get_logger().warn("Servo not active. Call /servo_pose_interface/enable service first.")
            return
        if pose.header.frame_id != self.planning_frame:
            self.get_logger().warn(f"Pose frame {pose.header.frame_id} != planning frame {self.planning_frame}")
        
        self.target_pose = pose
        self.was_at_target = False
        self.is_idle = False
        self.prev_pos_error = None
        self.prev_ori_error = None
        self.prev_time = None
        self.pos_error_integral = np.zeros(3)
        self.ori_error_integral = np.zeros(3)
        self.prev_linear_vel = np.zeros(3)
        self.prev_angular_vel = np.zeros(3)
        self.prev_total_error = None
        self.error_increasing_count = 0
        
        self.get_logger().info(
            f"\n\n{'='*50}\n"
            f"  NEW TARGET POSE RECEIVED\n"
            f"  Position: [{pose.pose.position.x:.3f}, {pose.pose.position.y:.3f}, {pose.pose.position.z:.3f}]\n"
            f"  Frame: {pose.header.frame_id}\n"
            f"{'='*50}\n"
        )

    # self-explanatory
    def get_current_pose(self) -> PoseStamped:
        try:
            # transformation between base and tool frames
            transform = self.tf_buffer.lookup_transform(
                self.planning_frame, self.ee_frame, rclpy.time.Time(), timeout=Duration(seconds=1.0)
            )
            #create PoseStamped message
            pose = PoseStamped()
            pose.header.frame_id = self.planning_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            return pose
        except Exception as e:
            self.get_logger().warn(f"Failed to get current pose: {e}")
            return None

    # checks if current pose is within tolerance of target       
    def is_at_target(self) -> bool:
        if self.target_pose is None:
            return False
        current_pose = self.get_current_pose()
        if current_pose is None:
            return False
        pos_dist, ori_dist = pose_distance(current_pose.pose, self.target_pose.pose)
        return pos_dist < self.pos_tol and ori_dist < self.ori_tol

    # bread and butter    
    def _control_loop(self):
        # if no target, then don't send movement commands
        if self.target_pose is None:
            if not self.is_idle:
                self._send_zero_twist()
                self.is_idle = True
            return
        
        # if at cant get curret pose, also do nothing
        current_pose = self.get_current_pose()
        if current_pose is None:
            if not self.is_idle:
                self._send_zero_twist()
                self.is_idle = True
            return
            
        self.is_idle = False
        
        # get errrors
        pos_error, ori_error = compute_pose_error(current_pose.pose, self.target_pose.pose)
        pos_dist = np.linalg.norm(pos_error)
        ori_dist = np.linalg.norm(ori_error)
        
        # if withing tolerance, then good, but only once
        if pos_dist < self.pos_tol and ori_dist < self.ori_tol:
            if not self.was_at_target:
                self.get_logger().info("Target pose reached!")
                self.was_at_target = True
                self._send_zero_twist()
                self.is_idle = True
                # clear target so arm doesn't chase it after teleop
                self.target_pose = None
            return
            
        self.was_at_target = False
        
        # if the arms moves away from the target, stop the movement
        current_total_error = pos_dist + ori_dist
        if self.prev_total_error is not None:
            error_delta = current_total_error - self.prev_total_error
            if error_delta > 0.005:
                self.error_increasing_count += 1
                if self.error_increasing_count > self.max_divergence_count:
                    self.get_logger().error(
                        f"ERROR DIVERGING! Stopping motion. Error: {current_total_error:.3f}m",
                        throttle_duration_sec=1.0
                    )
                    self._send_zero_twist()
                    self.target_pose = None
                    self.is_idle = True
                    return
            else:
                self.error_increasing_count = 0
        
        self.prev_total_error = current_total_error
        prev_pos_error_for_derivative = self.prev_pos_error
        prev_ori_error_for_derivative = self.prev_ori_error
        
        # get ROS time
        current_time = self.get_clock().now()
        dt = 1.0 / self.control_rate

        # calculate derivative of time
        if self.prev_time is not None:
            dt = (current_time - self.prev_time).nanoseconds / 1e9
            if dt <= 0:
                dt = 1.0 / self.control_rate
        
        # derviative term
        if prev_pos_error_for_derivative is not None and prev_ori_error_for_derivative is not None:
            pos_error_derivative = (pos_error - prev_pos_error_for_derivative) / dt
            ori_error_derivative = (ori_error - prev_ori_error_for_derivative) / dt
        else:
            pos_error_derivative = np.zeros(3)
            ori_error_derivative = np.zeros(3)
        
        # calculate unconditional integral term
        self.pos_error_integral += pos_error * dt
        self.ori_error_integral += ori_error * dt
        
        # anti windup
        self.pos_error_integral = np.clip(
            self.pos_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        self.ori_error_integral = np.clip(
            self.ori_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        
        self.prev_pos_error = pos_error.copy()
        self.prev_ori_error = ori_error.copy()
        self.prev_time = current_time
        
        # create gain arrays
        kp_pos = np.array([self.kp_x, self.kp_y, self.kp_z])
        ki_pos = np.array([self.ki_x, self.ki_y, self.ki_z])
        kd_pos = np.array([self.kd_x, self.kd_y, self.kd_z])
        
        # pid
        linear_vel = (
            kp_pos * pos_error + 
            ki_pos * self.pos_error_integral +
            kd_pos * pos_error_derivative
        )
        angular_vel = (
            self.kp_angular * ori_error + 
            self.ki_angular * self.ori_error_integral +
            self.kd_angular * ori_error_derivative
        )
        
        # invert y and z (empirically necessary due to frame convention mismatch)
        linear_vel[1] = -linear_vel[1]
        linear_vel[2] = -linear_vel[2]
        
        # same inversion needed for angular velocity (confirmed by diagnostic logs:
        # X-axis orientation converges, Y and Z diverge without inversion)
        angular_vel[1] = -angular_vel[1]
        angular_vel[2] = -angular_vel[2]
        
        # enforce minimum linear velocity to overcome deadbands
        lin_vel_norm = np.linalg.norm(linear_vel)
        if 1e-4 < lin_vel_norm < self.min_linear_vel:
            linear_vel = (linear_vel / lin_vel_norm) * self.min_linear_vel
        
        # velocities limits
        linear_vel = clamp_velocity(linear_vel, self.max_linear_vel)
        angular_vel = clamp_velocity(angular_vel, self.max_angular_vel)
        
        # low pass filter, using EMA
        # blends current velocity command with previous
        if self.vel_filter_alpha > 0:
            linear_vel = (self.vel_filter_alpha * linear_vel + 
                         (1 - self.vel_filter_alpha) * self.prev_linear_vel)
            angular_vel = (self.vel_filter_alpha * angular_vel + 
                          (1 - self.vel_filter_alpha) * self.prev_angular_vel)
        
        self.prev_linear_vel = linear_vel.copy()
        self.prev_angular_vel = angular_vel.copy()
        
        # terminal info - DEBUG: showing full angular velocity and orientation error vector
        target_q = self.target_pose.pose.orientation
        self.get_logger().info(
            f"LinVel: [{linear_vel[0]:.3f}, {linear_vel[1]:.3f}, {linear_vel[2]:.3f}] | "
            f"AngVel: [{angular_vel[0]:.3f}, {angular_vel[1]:.3f}, {angular_vel[2]:.3f}] | "
            f"PosErr: {pos_dist:.3f}m | OriErr: {ori_dist:.3f}rad\n"
            f"  OriErrVec: [{ori_error[0]:.4f}, {ori_error[1]:.4f}, {ori_error[2]:.4f}] | "
            f"CurrOri: [{current_pose.pose.orientation.x:.3f}, {current_pose.pose.orientation.y:.3f}, {current_pose.pose.orientation.z:.3f}, {current_pose.pose.orientation.w:.3f}] | "
            f"TgtOri: [{target_q.x:.3f}, {target_q.y:.3f}, {target_q.z:.3f}, {target_q.w:.3f}]",
            throttle_duration_sec=1.0
        )
        
        twist = TwistStamped()
        twist.header.frame_id = self.planning_frame
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x = linear_vel[0]
        twist.twist.linear.y = linear_vel[1]
        twist.twist.linear.z = linear_vel[2]
        twist.twist.angular.x = angular_vel[0]
        twist.twist.angular.y = angular_vel[1]
        twist.twist.angular.z = angular_vel[2]
        self.twist_pub.publish(twist)

    # brake the robot   
    def _send_zero_twist(self):
        twist = TwistStamped()
        twist.header.frame_id = self.planning_frame
        # ensure the message is the most recent one
        twist.header.stamp = self.get_clock().now().to_msg()
        self.twist_pub.publish(twist)
        # reset the filter
        self.prev_linear_vel = np.zeros(3)
        self.prev_angular_vel = np.zeros(3)


def main(args=None):
    rclpy.init(args=args)
    node = ServoPoseInterface()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.servo_active:
            node.stop_servo()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()