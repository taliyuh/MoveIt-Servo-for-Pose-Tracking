#!/usr/bin/env python3
# tbd: refactoring because it is too long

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

from .utils import compute_pose_error, pose_distance


class ServoPoseInterface(Node):
    
    def __init__(self):
        super().__init__("servo_pose_interface")
        
        # 999+ parameters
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
        self.derivative_filter_alpha = self.declare_parameter("derivative_filter_alpha", 0.1).value

        # servo state
        self.target_pose = None
        self.servo_active = False
        self.control_timer = None
        self.was_at_target = False
        self.is_idle = True
        self.paused = False
        self.halted = False
        
        # for detecting singularities
        self.stuck_counter = 0
        self.detour_active_frames = 0
        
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
        
        # frame correction: rotation from base_link to right_arm_base_link.
        self.frame_correction_R = None
        self._frame_correction_timer = self.create_timer(1.0, self._frame_straightening)
        
        # publishers
        self.twist_pub = self.create_publisher(
            TwistStamped, 
            "/servo_node/delta_twist_cmds", 
            1
        )
        
        # debugging tools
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
            self.servo_control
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

    def _frame_straightening(self):
            # the arm is mounted at 135 degree angle
            # it needs to be compensated for pid loop
            # works without it, but large overshoots occcur
        try:
            t = self.tf_buffer.lookup_transform(
                "right_arm_base_link", "base_link",
                rclpy.time.Time(), timeout=Duration(seconds=0.5)
            )
            q = t.transform.rotation
            self.frame_correction_R = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            self._frame_correction_timer.cancel()
        except Exception as e:
            self.get_logger().warn(
                f"Waiting for TF to cache frame correction: {e}",
                throttle_duration_sec=2.0
            )

    def _servo_status_cb(self, msg):
        self.current_servo_status = msg.data
        # source: documentation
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

    def servo_control(self, request, response):
        # if user sends true start servo
        if request.data:
            success = self.start_servo()
            response.success = success
            response.message = "Servo started" if success else "Failed to start servo"
        # if user sends false stop servo
        else:
            future = self.stop_servo()
            response.success = future is not None
            response.message = "Servo stop requested"
        return response

    def handle_pause(self, request, response):
        # pause not useful rn
        self.paused = request.data
        state_msg = "PAUSED" if self.paused else "RESUMED"
        self.get_logger().info(f"Servo {state_msg}")
        
        if self.paused:
            self._send_zero_twist()
            
        response.success = True
        response.message = state_msg.capitalize()
        return response

    # starting servo pipeline:
    def start_servo(self) -> bool:
        # check if servo is online
        if not self.switch_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Controller switch service not available")
            return False
        if not self.servo_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("Servo start service not available")
            return False
        
        # switch the controllers
        self.get_logger().info(f"Switching to {self.servo_controller_name}...")
        req = SwitchController.Request()
        req.deactivate_controllers = ["scaled_joint_trajectory_controller"]
        req.activate_controllers = [self.servo_controller_name]
        req.strictness = 1

        # send the request further
        future = self.switch_client.call_async(req)
        future.add_done_callback(self._on_switch_done)
        return True

    def _on_switch_done(self, future):
        # check if controllers were switched
        try:
            resultat = future.result()
            if not resultat.ok:
                self.get_logger().error("Failed to switch controllers")
                return
            self.get_logger().info("Controllers switched. Starting Servo...")
            self._send_servo_start_reqest()
        except Exception as e:
            self.get_logger().error(f"Switch service call failed: {e}")

    def _send_servo_start_reqest(self):
        # demand that servo starts
        req = Trigger.Request()
        future = self.servo_client.call_async(req)
        future.add_done_callback(self._on_servo_start_done)

    def _on_servo_start_done(self, future):
        # when servo starts, check if hardware started, create control timer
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

    def stop_servo(self):
        # stop the control timer, zero the velocities, switch back controllers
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
        return future

    def _on_stop_done(self, future):
        # check if stop was successfull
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
        # transform the incoming pose into planning frame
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
        
        transformed = self._transform_pose_to_planning_frame(pose)
        if transformed is None:
            self.get_logger().error("Could not transform target pose, ignoring.")
            return
        
        # checks if a pose is brand new
        is_new_macro_target = True
        if self.target_pose is not None:
            pos_dist, ori_dist = pose_distance(self.target_pose.pose, transformed.pose)
            if pos_dist < 0.05 and ori_dist < 0.1:
                is_new_macro_target = False

        self.target_pose = transformed
        self.was_at_target = False
        self.is_idle = False
        
        # if pose is new, restart pid 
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
            
            self.get_logger().info(
                f"\n\n{'='*50}\n"
                f"  NEW MACRO TARGET POSE RECEIVED\n"
                f"  Position: [{transformed.pose.position.x:.3f}, {transformed.pose.position.y:.3f}, {transformed.pose.position.z:.3f}]\n"
                f"  Frame: {transformed.header.frame_id} (original: {pose.header.frame_id})\n"
                f"{'='*50}\n"
            )

    def get_current_pose(self) -> PoseStamped:
        # what the name says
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
        
        # calculate and normalise the error
        pos_error, ori_error = compute_pose_error(current_pose.pose, self.target_pose.pose)
        pos_dist = np.linalg.norm(pos_error)
        ori_dist = np.linalg.norm(ori_error)
        
        # check if within tolerance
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
        
        # low-pass filter for smoothing
        self.prev_total_error = current_total_error
        
        current_time = self.get_clock().now()
        dt = 1.0 / self.control_rate

        if self.prev_time is not None:
            dt = (current_time - self.prev_time).nanoseconds / 1e9
            if dt <= 0:
                dt = 1.0 / self.control_rate
        
        # calculate dt, error derivative, run the number through ema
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
        
        # limit integral if you were to use it, i dont
        self.pos_error_integral = np.clip(
            self.pos_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        self.ori_error_integral = np.clip(
            self.ori_error_integral, -self.integral_windup_limit, self.integral_windup_limit
        )
        
        self.prev_pos_error = pos_error.copy()
        self.prev_ori_error = ori_error.copy()
        self.prev_time = current_time
        
        # calculate pid 
        kp_pos = np.array([self.kp_x, self.kp_y, self.kp_z])
        ki_pos = np.array([self.ki_x, self.ki_y, self.ki_z])
        kd_pos = np.array([self.kd_x, self.kd_y, self.kd_z])
        
        p_term_lin = kp_pos * pos_error
        i_term_lin = ki_pos * self.pos_error_integral
        d_term_lin = kd_pos * pos_error_derivative
        
        target_linear_vel = p_term_lin + i_term_lin + d_term_lin
        
        p_term_ang = self.kp_angular * ori_error
        i_term_ang = self.ki_angular * self.ori_error_integral
        d_term_ang = self.kd_angular * ori_error_derivative

        target_angular_vel = p_term_ang + i_term_ang + d_term_ang

        # publish debugging info
        self._publish_debug_vector(self.debug_pos_err_pub, pos_error)
        self._publish_debug_vector(self.debug_cmd_p_pub, p_term_lin)
        self._publish_debug_vector(self.debug_cmd_i_pub, i_term_lin)
        self._publish_debug_vector(self.debug_cmd_d_pub, d_term_lin)
        
        self._publish_debug_vector(self.debug_ori_err_pub, ori_error)
        self._publish_debug_vector(self.debug_ori_cmd_p_pub, p_term_ang)
        self._publish_debug_vector(self.debug_ori_cmd_i_pub, i_term_ang)
        self._publish_debug_vector(self.debug_ori_cmd_d_pub, d_term_ang)

        # stop moving when within tolerance
        if pos_dist < self.pos_tol:
            target_linear_vel = np.zeros(3)
            current_linear_speed = 0.0
        else:
            # bump velocity to minimal
            current_linear_speed = np.linalg.norm(target_linear_vel)
            if 0.0 < current_linear_speed < self.min_linear_vel:
                target_linear_vel = target_linear_vel * (self.min_linear_vel / current_linear_speed)
                current_linear_speed = self.min_linear_vel

        if ori_dist < self.ori_tol:
            target_angular_vel = np.zeros(3)
            current_rotation_speed = 0.0
        else:
            current_rotation_speed = np.linalg.norm(target_angular_vel)
            if 0.0 < current_rotation_speed < self.min_angular_vel:
                target_angular_vel = target_angular_vel * (self.min_angular_vel / current_rotation_speed)
                current_rotation_speed = self.min_angular_vel

        # ok so normally when position error was small and rotation was big the arm acted very weird
        # this intends to make both movement finish at approx. the same time
        if pos_dist > self.pos_tol and ori_dist > self.ori_tol:
            time_to_target_position = pos_dist / (current_linear_speed + 1e-6)
            time_to_target_rotation = ori_dist / (current_rotation_speed + 1e-6)
            if time_to_target_position < time_to_target_rotation:
                target_linear_vel *= (time_to_target_position / time_to_target_rotation)
                current_linear_speed = np.linalg.norm(target_linear_vel)
            else:
                target_angular_vel *= (time_to_target_rotation / time_to_target_position)
                current_rotation_speed = np.linalg.norm(target_angular_vel)

        lin_scale = self.max_linear_vel / current_linear_speed if current_linear_speed > self.max_linear_vel else 1.0
        ang_scale = self.max_angular_vel / current_rotation_speed if current_rotation_speed > self.max_angular_vel else 1.0
        global_scale = min(lin_scale, ang_scale)
        
        target_linear_vel *= global_scale
        target_angular_vel *= global_scale
        
        # detecting singularities or ik failure
        actual_lin_vel = np.linalg.norm(self.filtered_pos_error_derivative)
        act_ang_vel = np.linalg.norm(self.filtered_ori_error_derivative)
        cmd_current_linear_speed = np.linalg.norm(self.current_linear_vel)
        cmd_current_rotation_speed = np.linalg.norm(self.current_angular_vel)
        
        # if commanded and actual velocities are different, stop
        is_stuck = False
        if cmd_current_rotation_speed > 0.15 and act_ang_vel < 0.02:
            is_stuck = True
        if cmd_current_linear_speed > 0.05 and actual_lin_vel < 0.01:
            is_stuck = True
            
        if is_stuck and not self.is_idle:
            self.stuck_counter += 1
        else:
            self.stuck_counter = 0
            
        # if stuck too long or singularity message
        if self.stuck_counter > int(0.15 * self.control_rate) or self.current_servo_status == 1:
            if self.stuck_counter > 0:
                self.get_logger().warn("IK FAILURE DETECTED (Robot stuck). Triggering detour & resetting internal state.", throttle_duration_sec=1.0)
                # reset accumulators to prevent violent jerk in case ik eventually solves
                self.pos_error_integral = np.zeros(3)
                self.ori_error_integral = np.zeros(3)
                self.current_linear_vel = np.zeros(3)
                self.current_angular_vel = np.zeros(3)
                self.stuck_counter = 0
                
            self.detour_active_frames = int(0.15 * self.control_rate)

        # TBD not fully functional
        # goal: when close to singularity, change trajectory slightly   
        if self.detour_active_frames > 0:
            self.detour_active_frames -= 1
            rotation_axis = ori_error / (ori_dist + 1e-6)
            detour_dir = np.cross(rotation_axis, np.array([0.0, 0.0, 1.0]))
            if np.linalg.norm(detour_dir) < 1e-3:
                detour_dir = np.cross(rotation_axis, np.array([0.0, 1.0, 0.0]))
            detour_dir = detour_dir / np.linalg.norm(detour_dir)
            target_linear_vel = detour_dir * 0.10
            target_angular_vel = np.zeros(3)
        
        max_dv_linear = self.max_linear_accel * dt
        max_dv_angular = self.max_angular_accel * dt
        
        delta_v_linear = target_linear_vel - self.current_linear_vel
        delta_v_angular = target_angular_vel - self.current_angular_vel
        
        # limit the max velocities
        delta_v_linear = np.clip(delta_v_linear, -max_dv_linear, max_dv_linear)
        delta_v_angular = np.clip(delta_v_angular, -max_dv_angular, max_dv_angular)
        
        self.current_linear_vel += delta_v_linear
        self.current_angular_vel += delta_v_angular

        # take into the account 135 degree rotation mentioned earlier
        twist_linear = self.current_linear_vel.copy()
        twist_angular = self.current_angular_vel.copy()
            
        if self.frame_correction_R is not None:
            twist_linear = self.frame_correction_R @ twist_linear
            twist_angular = self.frame_correction_R @ twist_angular
        else:
            return
        
        # package the message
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

        # logging
        # update feely or delete completely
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

    # send zero velociries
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
        node.get_logger().info("KeyboardInterrupt received, cleaning up...")
    finally:
        if node.servo_active:
            node.get_logger().info("Waiting for controllers to switch to safe mode...")
            future = node.stop_servo()
            if future is not None:
                rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == "__main__":
    main()