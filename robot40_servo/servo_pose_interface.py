#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped
from std_srvs.srv import Trigger, SetBool
from controller_manager_msgs.srv import SwitchController
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs
import numpy as np
from std_msgs.msg import Int8
from scipy.spatial.transform import Rotation as R

from .utils import compute_pose_error, clamp_velocity, pose_distance


class ServoPoseInterface(Node):
    
    def __init__(self):
        super().__init__("servo_pose_interface")
        
        # all the parameters
        self.ee_frame = self.declare_parameter("ee_frame", "right_arm_tool0").value
        self.planning_frame = self.declare_parameter("planning_frame", "base_link").value
        self.control_rate = self.declare_parameter("control_rate", 100.0).value
        self.kp_x = self.declare_parameter("kp_x", 1.5).value
        self.ki_x = self.declare_parameter("ki_x", 0.0).value
        self.kd_x = self.declare_parameter("kd_x", 0.0).value
        self.kp_y = self.declare_parameter("kp_y", 1.5).value
        self.ki_y = self.declare_parameter("ki_y", 0.0).value
        self.kd_y = self.declare_parameter("kd_y", 0.0).value
        self.kp_z = self.declare_parameter("kp_z", 1.5).value
        self.ki_z = self.declare_parameter("ki_z", 0.0).value
        self.kd_z = self.declare_parameter("kd_z", 0.0).value
        self.kp_angular = self.declare_parameter("kp_angular", 1.0).value
        self.ki_angular = self.declare_parameter("ki_angular", 0.0).value
        self.kd_angular = self.declare_parameter("kd_angular", 0.0).value
        self.min_linear_vel = self.declare_parameter("min_linear_vel", 0.01).value
        self.min_angular_vel = self.declare_parameter("min_angular_vel", 0.1).value
        self.max_linear_vel = self.declare_parameter("max_linear_vel", 0.2).value
        self.max_angular_vel = self.declare_parameter("max_angular_vel", 0.3).value
        self.max_linear_accel = self.declare_parameter("max_linear_accel", 0.5).value
        self.max_angular_accel = self.declare_parameter("max_angular_accel", 1.0).value
        self.pos_tol = self.declare_parameter("position_tolerance", 0.002).value
        self.ori_tol = self.declare_parameter("orientation_tolerance", 0.05).value
        self.integral_windup_limit = self.declare_parameter("integral_windup_limit", 0.5).value
        self.auto_start = self.declare_parameter("auto_start", False).value
        self.servo_controller_name = self.declare_parameter("servo_controller_name", "forward_velocity_controller").value
        
        # New parameter for derivative low-pass filtering
        self.derivative_filter_alpha = self.declare_parameter("derivative_filter_alpha", 0.1).value

        # servo state
        self.target_pose = None
        self.servo_active = False
        self.control_timer = None
        self.was_at_target = False
        self.is_idle = True
        self.paused = False
        self.halted = False  # emergency halt flag — set by critical servo status
        
        # pid state
        self.prev_pos_error = None
        self.prev_ori_error = None
        self.prev_time = None
        self.pos_error_integral = np.zeros(3)
        self.ori_error_integral = np.zeros(3)
        self.filtered_pos_error_derivative = np.zeros(3)
        self.filtered_ori_error_derivative = np.zeros(3)
        
        # low pass filter
        self.current_linear_vel = np.zeros(3)
        self.current_angular_vel = np.zeros(3)
        
        # servo debug
        self.current_servo_status = None
        self.prev_total_error = None
        self.error_increasing_count = 0
        self.max_divergence_count = 20
        
        # critical status codes that require immediate halt
        self.HALT_STATUS_CODES = {2, 4, 5}  # HALT_FOR_SINGULARITY, HALT_FOR_COLLISION, JOINT_BOUND

        # tf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Frame correction: rotation from base_link to right_arm_base_link.
        # Replaces the old sign-flip approximation (Rx(180°)) with the
        # actual rotation (Rx(135°)), eliminating Y↔Z cross-coupling.
        self.frame_correction_R = None
        self._frame_correction_timer = self.create_timer(1.0, self._cache_frame_correction)
        
        # publishers
        self.twist_pub = self.create_publisher(
            TwistStamped, 
            "/servo_node/delta_twist_cmds", 
            1
        )
        
        # Debug Publishers
        self.debug_pos_err_pub = self.create_publisher(Vector3Stamped, "~/debug/pos_error", 1)
        self.debug_cmd_p_pub = self.create_publisher(Vector3Stamped, "~/debug/cmd_p", 1)
        self.debug_cmd_i_pub = self.create_publisher(Vector3Stamped, "~/debug/cmd_i", 1)
        self.debug_cmd_d_pub = self.create_publisher(Vector3Stamped, "~/debug/cmd_d", 1)
        
        self.debug_ori_err_pub = self.create_publisher(Vector3Stamped, "~/debug/ori_error", 1)
        self.debug_ori_cmd_p_pub = self.create_publisher(Vector3Stamped, "~/debug/ori_cmd_p", 1)
        self.debug_ori_cmd_i_pub = self.create_publisher(Vector3Stamped, "~/debug/ori_cmd_i", 1)
        self.debug_ori_cmd_d_pub = self.create_publisher(Vector3Stamped, "~/debug/ori_cmd_d", 1)
        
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

    def _cache_frame_correction(self):
        """Cache the rotation matrix from base_link to right_arm_base_link.
        
        This replaces the old Rx(180°) sign-flip approximation with the
        actual Rx(135°) rotation, eliminating Y↔Z cross-axis coupling.
        The mount joint is fixed, so this only needs to run once.
        """
        try:
            t = self.tf_buffer.lookup_transform(
                "right_arm_base_link", "base_link",
                rclpy.time.Time(), timeout=Duration(seconds=0.5)
            )
            q = t.transform.rotation
            self.frame_correction_R = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            self._frame_correction_timer.cancel()
            self.get_logger().info(
                f"Frame correction matrix cached (base_link → right_arm_base_link):\n"
                f"  {self.frame_correction_R[0]}\n"
                f"  {self.frame_correction_R[1]}\n"
                f"  {self.frame_correction_R[2]}"
            )
        except Exception as e:
            self.get_logger().warn(
                f"Waiting for TF to cache frame correction: {e}",
                throttle_duration_sec=2.0
            )

    def _servo_status_cb(self, msg):
        self.current_servo_status = msg.data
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

        # EMERGENCY HALT
        if msg.data in self.HALT_STATUS_CODES and not self.halted:
            status_name = status_names.get(msg.data, f"UNKNOWN({msg.data})")
            self.get_logger().error(
                f"EMERGENCY HALT! Servo reported: {status_name}. "
                f"Sending zero twist and clearing target to prevent further damage."
            )
            self.halted = True
            self._send_zero_twist()
            self.target_pose = None
            self.is_idle = True
            return

        if msg.data not in [0, 1]:
            status_name = status_names.get(msg.data, f"UNKNOWN({msg.data})")
            self.get_logger().warn(f"Servo status: {status_name}", throttle_duration_sec=1.0)

    def auto_start_servo(self):
        self.start_timer.cancel()
        if self.start_servo():
            self.get_logger().info("Auto-start successful")
        else:
            self.get_logger().error("Auto-start failed")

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

    def handle_pause(self, request, response):
        self.paused = request.data
        state_msg = "PAUSED" if self.paused else "RESUMED"
        self.get_logger().info(f"Servo {state_msg}")
        
        if self.paused:
            self._send_zero_twist()
            
        response.success = True
        response.message = state_msg.capitalize()
        return response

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

    def _send_servo_start_req(self):
        req = Trigger.Request()
        future = self.servo_client.call_async(req)
        future.add_done_callback(self._on_servo_start_done)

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

    def stop_servo(self) -> bool:
        if self.control_timer is not None:
            self.control_timer.cancel()
            self.control_timer = None
            self.get_logger().info("Control timer cancelled")
            
        self._send_zero_twist()
        self.target_pose = None
        self.get_logger().info("Switching to trajectory controller...")
        
        req = SwitchController.Request()
        req.deactivate_controllers = [self.servo_controller_name]
        req.activate_controllers = ["scaled_joint_trajectory_controller"]
        req.strictness = 1
        future = self.switch_client.call_async(req)
        future.add_done_callback(self._on_stop_done)
        return True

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

    def _transform_pose_to_planning_frame(self, pose: PoseStamped) -> PoseStamped:
        """Transform a pose into the planning_frame using TF2."""
        if pose.header.frame_id == self.planning_frame:
            return pose
        try:
            return self.tf_buffer.transform(pose, self.planning_frame, timeout=Duration(seconds=0.1))
        except Exception as e:
            self.get_logger().error(f"Failed to transform pose from {pose.header.frame_id} to {self.planning_frame}: {e}")
            return None

    def set_target_pose(self, pose: PoseStamped):
        if not self.servo_active:
            self.get_logger().warn("Servo not active yet, but saving target pose.", throttle_duration_sec=2.0)
        
        # Transform pose into planning_frame (right_arm_base_link)
        transformed = self._transform_pose_to_planning_frame(pose)
        if transformed is None:
            self.get_logger().error("Could not transform target pose, ignoring.")
            return
            
        is_new_macro_target = True
        if self.target_pose is not None:
            pos_dist, ori_dist = pose_distance(self.target_pose.pose, transformed.pose)
            if pos_dist < 0.05 and ori_dist < 0.1:
                is_new_macro_target = False

        self.target_pose = transformed
        self.was_at_target = False
        self.is_idle = False
        
        if is_new_macro_target:
            self.prev_pos_error = None
            self.prev_ori_error = None
            self.prev_time = None
            self.pos_error_integral = np.zeros(3)
            self.ori_error_integral = np.zeros(3)
            self.filtered_pos_error_derivative = np.zeros(3)
            self.filtered_ori_error_derivative = np.zeros(3)
            self.prev_total_error = None
            self.error_increasing_count = 0
            if self.halted:
                self.get_logger().warn("Halt flag cleared by new macro target. Resuming servo control.")
                self.halted = False
            
            self.get_logger().info(
                f"\n\n{'='*50}\n"
                f"  NEW MACRO TARGET POSE RECEIVED\n"
                f"  Position: [{transformed.pose.position.x:.3f}, {transformed.pose.position.y:.3f}, {transformed.pose.position.z:.3f}]\n"
                f"  Frame: {transformed.header.frame_id} (original: {pose.header.frame_id})\n"
                f"{'='*50}\n"
            )

    def get_current_pose(self) -> PoseStamped:
        try:
            transform = self.tf_buffer.lookup_transform(
                self.planning_frame, self.ee_frame, rclpy.time.Time(), timeout=Duration(seconds=0.01)
            )
            pose = PoseStamped()
            pose.header.frame_id = self.planning_frame
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = transform.transform.translation.x
            pose.pose.position.y = transform.transform.translation.y
            pose.pose.position.z = transform.transform.translation.z
            pose.pose.orientation = transform.transform.rotation
            return pose
        except Exception as e:
            self.get_logger().warn(f"TF Lookup failed: {e}", throttle_duration_sec=1.0)
            return None

    def is_at_target(self) -> bool:
        if self.target_pose is None:
            return False
        current_pose = self.get_current_pose()
        if current_pose is None:
            return False
        pos_dist, ori_dist = pose_distance(current_pose.pose, self.target_pose.pose)
        return pos_dist < self.pos_tol and ori_dist < self.ori_tol

    def _publish_debug_vector(self, publisher, vector):
        msg = Vector3Stamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.planning_frame
        msg.vector.x = float(vector[0])
        msg.vector.y = float(vector[1])
        msg.vector.z = float(vector[2])
        publisher.publish(msg)

    def _control_loop(self):
        if self.halted:
            return
        
        if self.target_pose is None or self.paused:
            if not self.is_idle:
                self._send_zero_twist()
                self.is_idle = True
            return
        
        current_pose = self.get_current_pose()
        if current_pose is None:
            return
            
        self.is_idle = False
        
        pos_error, ori_error = compute_pose_error(current_pose.pose, self.target_pose.pose)
        pos_dist = np.linalg.norm(pos_error)
        ori_dist = np.linalg.norm(ori_error)
        
        if pos_dist < self.pos_tol and ori_dist < self.ori_tol:
            if not self.was_at_target:
                self.get_logger().info("Target pose reached!")
                self.was_at_target = True
                self._send_zero_twist()
                self.is_idle = True
                self.target_pose = None
            return
            
        self.was_at_target = False
        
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
        
        current_time = self.get_clock().now()
        dt = 1.0 / self.control_rate

        if self.prev_time is not None:
            dt = (current_time - self.prev_time).nanoseconds / 1e9
            if dt <= 0:
                dt = 1.0 / self.control_rate
        
        if self.prev_pos_error is not None and self.prev_ori_error is not None:
            raw_pos_derivative = (pos_error - self.prev_pos_error) / dt
            raw_ori_derivative = (ori_error - self.prev_ori_error) / dt
            
            self.filtered_pos_error_derivative = (self.derivative_filter_alpha * raw_pos_derivative) + \
                                                 ((1.0 - self.derivative_filter_alpha) * self.filtered_pos_error_derivative)
            self.filtered_ori_error_derivative = (self.derivative_filter_alpha * raw_ori_derivative) + \
                                                 ((1.0 - self.derivative_filter_alpha) * self.filtered_ori_error_derivative)
        else:
            self.filtered_pos_error_derivative = np.zeros(3)
            self.filtered_ori_error_derivative = np.zeros(3)
            
        pos_error_derivative = self.filtered_pos_error_derivative
        ori_error_derivative = self.filtered_ori_error_derivative

        # CONDITIONAL INTEGRAL: Only accumulate when close to target
        # During fast approach, integral stays zero to prevent overshoot
        # Near target, integral engages but resets on axes that reach tolerance.
        integral_activation_dist = 0.1  # meters
        
        for i in range(3):
            # Positional Integral
            if abs(pos_error[i]) < integral_activation_dist:
                # Add to integral (do not reset at 0! Integral holds steady state)
                self.pos_error_integral[i] += pos_error[i] * dt
            else:
                # Reset if far away to prevent windup during cruise
                self.pos_error_integral[i] = 0.0
                
            # Orientational Integral    
            if abs(ori_error[i]) < 0.2:  # rad
                self.ori_error_integral[i] += ori_error[i] * dt
            else:
                self.ori_error_integral[i] = 0.0
        
        self.pos_error_integral = np.clip(
            self.pos_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        self.ori_error_integral = np.clip(
            self.ori_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        
        self.prev_pos_error = pos_error.copy()
        self.prev_ori_error = ori_error.copy()
        self.prev_time = current_time
        
        kp_pos = np.array([self.kp_x, self.kp_y, self.kp_z])
        ki_pos = np.array([self.ki_x, self.ki_y, self.ki_z])
        kd_pos = np.array([self.kd_x, self.kd_y, self.kd_z])
        
        # --- SPLIT PID TERMS FOR DEBUGGING ---
        p_term_lin = kp_pos * pos_error
        i_term_lin = ki_pos * self.pos_error_integral
        d_term_lin = kd_pos * pos_error_derivative
        
        target_linear_vel = p_term_lin + i_term_lin + d_term_lin
        
        # Publish Debug Data
        self._publish_debug_vector(self.debug_pos_err_pub, pos_error)
        self._publish_debug_vector(self.debug_cmd_p_pub, p_term_lin)
        self._publish_debug_vector(self.debug_cmd_i_pub, i_term_lin)
        self._publish_debug_vector(self.debug_cmd_d_pub, d_term_lin)

        p_term_ang = self.kp_angular * ori_error
        i_term_ang = self.ki_angular * self.ori_error_integral
        d_term_ang = self.kd_angular * ori_error_derivative

        # Publish Orientation Debug Data
        self._publish_debug_vector(self.debug_ori_err_pub, ori_error)
        self._publish_debug_vector(self.debug_ori_cmd_p_pub, p_term_ang)
        self._publish_debug_vector(self.debug_ori_cmd_i_pub, i_term_ang)
        self._publish_debug_vector(self.debug_ori_cmd_d_pub, d_term_ang)

        target_angular_vel = (
            self.kp_angular * ori_error + 
            self.ki_angular * self.ori_error_integral +
            self.kd_angular * ori_error_derivative
        )

        # Radial Deadband & Zeroing
        # Prevents limit cycles by avoiding per-axis bang-bang boosting
        pos_dist_current = np.linalg.norm(pos_error)
        ori_dist_current = np.linalg.norm(ori_error)

        if pos_dist_current < self.pos_tol:
            target_linear_vel = np.zeros(3)
        else:
            lin_mag = np.linalg.norm(target_linear_vel)
            if 0.0 < lin_mag < self.min_linear_vel:
                target_linear_vel = target_linear_vel * (self.min_linear_vel / lin_mag)

        if ori_dist_current < self.ori_tol:
            target_angular_vel = np.zeros(3)
        else:
            ang_mag = np.linalg.norm(target_angular_vel)
            if 0.0 < ang_mag < self.min_angular_vel:
                target_angular_vel = target_angular_vel * (self.min_angular_vel / ang_mag)
        
        # Radial maximum clamping (preserves perfect 3D vector direction)
        lin_mag_clamp = np.linalg.norm(target_linear_vel)
        if lin_mag_clamp > self.max_linear_vel:
            target_linear_vel = target_linear_vel * (self.max_linear_vel / lin_mag_clamp)
            
        ang_mag_clamp = np.linalg.norm(target_angular_vel)
        if ang_mag_clamp > self.max_angular_vel:
            target_angular_vel = target_angular_vel * (self.max_angular_vel / ang_mag_clamp)
        
        max_dv_linear = self.max_linear_accel * dt
        max_dv_angular = self.max_angular_accel * dt
        
        delta_v_linear = target_linear_vel - self.current_linear_vel
        delta_v_angular = target_angular_vel - self.current_angular_vel
        
        # Per-axis acceleration limiting
        delta_v_linear = np.clip(delta_v_linear, -max_dv_linear, max_dv_linear)
        delta_v_angular = np.clip(delta_v_angular, -max_dv_angular, max_dv_angular)
        
        self.current_linear_vel += delta_v_linear
        self.current_angular_vel += delta_v_angular

        # Final frame correction applied strictly to the output twist commands
        # so that intermediate logic (deadband, axis zeroing) executes in the correct frame.
        twist_linear = self.current_linear_vel.copy()
        twist_angular = self.current_angular_vel.copy()
            
        if self.frame_correction_R is not None:
            twist_linear = self.frame_correction_R @ twist_linear
            twist_angular = self.frame_correction_R @ twist_angular
        else:
            # Fallback to sign flip until TF is available
            twist_linear[1] = -twist_linear[1]
            twist_linear[2] = -twist_linear[2]
            twist_angular[1] = -twist_angular[1]
            twist_angular[2] = -twist_angular[2]
        
        twist = TwistStamped()
        twist.header.frame_id = self.planning_frame
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x = twist_linear[0]
        twist.twist.linear.y = twist_linear[1]
        twist.twist.linear.z = twist_linear[2]
        twist.twist.angular.x = twist_angular[0]
        twist.twist.angular.y = twist_angular[1]
        twist.twist.angular.z = twist_angular[2]
        self.twist_pub.publish(twist)

        target_q = self.target_pose.pose.orientation
        self.get_logger().info(
            f"LinVel: [{self.current_linear_vel[0]:.3f}, {self.current_linear_vel[1]:.3f}, {self.current_linear_vel[2]:.3f}] | "
            f"AngVel: [{self.current_angular_vel[0]:.3f}, {self.current_angular_vel[1]:.3f}, {self.current_angular_vel[2]:.3f}] \n"
            f"PosErr: {pos_dist:.3f}m | OriErr: {ori_dist:.3f}rad | "
            f"PosErrVec: [{pos_error[0]:.4f}, {pos_error[1]:.4f}, {pos_error[2]:.4f}] | "
            f"  OriErrVec: [{ori_error[0]:.4f}, {ori_error[1]:.4f}, {ori_error[2]:.4f}] \n "
            f"CurrOri: [{current_pose.pose.orientation.x:.3f}, {current_pose.pose.orientation.y:.3f}, {current_pose.pose.orientation.z:.3f}, {current_pose.pose.orientation.w:.3f}] | "
            f"TgtOri: [{target_q.x:.3f}, {target_q.y:.3f}, {target_q.z:.3f}, {target_q.w:.3f}]",
            throttle_duration_sec=0.5
        )

    def _send_zero_twist(self):
        twist = TwistStamped()
        twist.header.frame_id = self.planning_frame
        twist.header.stamp = self.get_clock().now().to_msg()
        self.twist_pub.publish(twist)
        self.current_linear_vel = np.zeros(3)
        self.current_angular_vel = np.zeros(3)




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