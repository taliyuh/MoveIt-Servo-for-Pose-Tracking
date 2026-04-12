#!/usr/bin/env python3
import time
import signal
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_srvs.srv import SetBool
from std_msgs.msg import Float64MultiArray, Int8
from tf2_ros import Buffer, TransformListener
import numpy as np
from scipy.spatial.transform import Rotation as R

from .utils import compute_pose_error, pose_distance, colours
from .config import ServoConfig, ServoState
from .pid_controller import PIDController
from .debug_publisher import DebugPublisher
from .singularity_guard import SingularityGuard, SingularityAction
from .servo_lifecycle import ServoLifecycle

class ServoPoseInterface(Node):
    def __init__(self):
        super().__init__("servo_pose_interface")
        
        # parameters definition
        self.ee_frame = self.declare_parameter("ee_frame", "right_arm_tool0").value
        self.planning_frame = self.declare_parameter("planning_frame", "base_link").value
        auto_start = self.declare_parameter("auto_start", False).value
        servo_controller_name = self.declare_parameter("servo_controller_name", "forward_velocity_controller").value
        
        # pid config
        self.config = ServoConfig(
            control_rate=self.declare_parameter("control_rate", 100.0).value,
            kp_pos=np.array([
                self.declare_parameter("kp_x", 1.5).value,
                self.declare_parameter("kp_y", 1.5).value,
                self.declare_parameter("kp_z", 1.5).value
            ]),
            ki_pos=np.array([
                self.declare_parameter("ki_x", 0.0).value,
                self.declare_parameter("ki_y", 0.0).value,
                self.declare_parameter("ki_z", 0.0).value
            ]),
            kd_pos=np.array([
                self.declare_parameter("kd_x", 0.0).value,
                self.declare_parameter("kd_y", 0.0).value,
                self.declare_parameter("kd_z", 0.0).value
            ]),
            kp_angular=self.declare_parameter("kp_angular", 1.0).value,
            ki_angular=self.declare_parameter("ki_angular", 0.0).value,
            kd_angular=self.declare_parameter("kd_angular", 0.0).value,
            min_linear_vel=self.declare_parameter("min_linear_vel", 0.01).value,
            min_angular_vel=self.declare_parameter("min_angular_vel", 0.1).value,
            max_linear_vel=self.declare_parameter("max_linear_vel", 0.2).value,
            max_angular_vel=self.declare_parameter("max_angular_vel", 0.3).value,
            max_linear_accel=self.declare_parameter("max_linear_accel", 0.5).value,
            max_angular_accel=self.declare_parameter("max_angular_accel", 1.0).value,
            pos_tol=self.declare_parameter("position_tolerance", 0.002).value,
            ori_tol=self.declare_parameter("orientation_tolerance", 0.05).value,
            integral_windup_limit=self.declare_parameter("integral_windup_limit", 0.5).value,
            derivative_filter_alpha=self.declare_parameter("derivative_filter_alpha", 0.1).value
        )
        
        # state
        self.state = ServoState.OFF
        self.target_pose = None
        self.current_servo_status = 0
        
        # frame correction
        self.frame_correction_R = None
        
        # pid params
        self.pid_pos = PIDController(
            self.config.kp_pos, self.config.ki_pos, self.config.kd_pos,
            self.config.integral_windup_limit, self.config.derivative_filter_alpha
        )
        self.pid_ori = PIDController(
            [self.config.kp_angular]*3, [self.config.ki_angular]*3, [self.config.kd_angular]*3,
            self.config.integral_windup_limit, self.config.derivative_filter_alpha
        )
        
        # other helpers
        self.singularity_guard = SingularityGuard(self.config.control_rate)
        self.debug = DebugPublisher(self, self.planning_frame)
        self.lifecycle = ServoLifecycle(
            self, servo_controller_name, 
            self._on_lifecycle_started, 
            self._send_zero_twist
        )
        
        # velocity trackers
        self.current_linear_vel = np.zeros(3)
        self.current_angular_vel = np.zeros(3)
        self.prev_total_error = None
        self.error_increasing_count = 0
        self.max_divergence_count = 20
        self.prev_time = None
        self.control_timer = None

        # tf
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._frame_correction_timer = self.create_timer(1.0, self._frame_straightening)
        
        # ros graph
        self.twist_pub = self.create_publisher(TwistStamped, "/servo_node/delta_twist_cmds", 1)
        self.direct_velocity_pub = self.create_publisher(Float64MultiArray, "/forward_velocity_controller/commands", 10)
        
        self.target_pose_sub = self.create_subscription(PoseStamped, "~/target_pose", self.set_target_pose, 10)
        self.servo_status_sub = self.create_subscription(Int8, "/servo_node/status", self._servo_status_cb, 10)
        
        self.servo_control_service = self.create_service(SetBool, "~/enable", self.servo_control)
        self.pause_service = self.create_service(SetBool, "~/pause_servo", self.handle_pause)

        # for which error codes to halt
        self.HALT_STATUS_CODES = {2, 4, 5} # HALT_FOR_SINGULARITY, HALT_FOR_COLLISION, JOINT_BOUND
        
        self.get_logger().info("Servo pose interface initialised")

        if auto_start:
            self.get_logger().info("Starting servo group")
            self.start_timer = self.create_timer(2.0, self._auto_start)

    def _auto_start(self):
        # one-shot timer callback
        # triggers if auto_start is enabled
        self.start_timer.cancel()
        if self.lifecycle.start():
            self.get_logger().info(f"{colours.GREEN}Auto-start successful{colours.RESET}")
        else:
            self.get_logger().error(f"{colours.RED}Auto-start failed{colours.RESET}")

    def _on_lifecycle_started(self):
        # callback triggered when controllers switched on successfully and moveit servo is ready
        # transitions state to IDLE, starts control loop timer
        self.state = ServoState.IDLE
        if self.control_timer is None:
            period = 1.0 / self.config.control_rate
            self.control_timer = self.create_timer(period, self._control_loop)
            self.get_logger().info(f"{colours.CYAN}Control loop timer started at {self.config.control_rate}Hz{colours.RESET}")

    def _wait_for_clock(self):
        # helper to ensure we don't start TF lookups before the clock is established
        now = self.get_clock().now()
        if now.nanoseconds == 0:
            return False
        return True

    def _frame_straightening(self):
        # timer callback to apply static rotational offset between base_link and right_arm_base_link
        # cancels itself to save resources once the transform is successful
        if not self._wait_for_clock():
            self.get_logger().info("Waiting for clock to stabilize...", throttle_duration_sec=5.0)
            return

        try:
            # We look for the transform at any time (Time(0)) as it is usually static
            t = self.tf_buffer.lookup_transform(
                "right_arm_base_link", "base_link",
                rclpy.time.Time(), timeout=Duration(seconds=0.5)
            )
            q = t.transform.rotation
            self.frame_correction_R = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            self._frame_correction_timer.cancel()
            self.get_logger().info(f"{colours.GREEN}Frame correction transform cached successfully.{colours.RESET}")
        except Exception as e:
            self.get_logger().warn(
                f"Waiting for frame correction (base_link -> right_arm_base_link): {e}",
                throttle_duration_sec=5.0
            )

    def _servo_status_cb(self, msg):
        # passes start/stop requests to ServoLifecycle manager
        # updates node's internal status accordingly
        self.current_servo_status = msg.data
        status_names = {-1: "INVALID", 0: "NO_WARNING", 1: "DECELERATE_FOR_APPROACHING_SINGULARITY", 2: "HALT_FOR_SINGULARITY", 3: "DECELERATE_FOR_COLLISION", 4: "HALT_FOR_COLLISION", 5: "JOINT_BOUND", 6: "DECELERATE_FOR_LEAVING_SINGULARITY"}

        if msg.data in self.HALT_STATUS_CODES and self.state != ServoState.HALTED_ERROR:
            status_name = status_names.get(msg.data, f"UNKNOWN({msg.data})")
            self.get_logger().error(
                f"{colours.RED}EMERGENCY HALT! Servo reported: {status_name}.{colours.RESET} "
                f"Sending zero twist and clearing target to prevent further damage."
            )
            self.state = ServoState.HALTED_ERROR
            self._send_zero_twist()
            self.target_pose = None
            return

        if msg.data not in [0, 1]:
            status_name = status_names.get(msg.data, f"UNKNOWN({msg.data})")
            self.get_logger().warn(f"{colours.YELLOW}Servo status: {status_name}{colours.RESET}", throttle_duration_sec=1.0)

    def servo_control(self, request, response):
        # service callback for ~/enable
        # passes start/stop requests to ServoLifecycle manager,  updates internal state appropriately
        success = False
        if request.data:
            success = self.lifecycle.start()
            if success:
                response.message = f"{colours.GREEN}Servo started{colours.RESET}" 
            else:
                response.message = f"{colours.RED}Failed to start servo{colours.RESET}"
        else:
            self.lifecycle.stop()
            self.state = ServoState.OFF
            success = True
            response.message = "{colours.GREEN}Servo stopped{colours.RESET}"
        response.success = success
        return response

    def handle_pause(self, request, response):
        # service callback to temporarely suspend movement
        if request.data:
            self.state = ServoState.PAUSED
            self._send_zero_twist()
            msg = "PAUSED"
        else:
            if self.state == ServoState.PAUSED:
                self.state = ServoState.IDLE
            msg = "RESUMED"
            
        self.get_logger().info(f"Servo {msg}")
        response.success = True
        response.message = msg.capitalize()
        return response

    def _transform_pose_to_planning_frame(self, pose: PoseStamped) -> PoseStamped:
        # guarantees incoming target pose is in base_link
        if pose.header.frame_id == self.planning_frame:
            return pose
        try:
            return self.tf_buffer.transform(pose, self.planning_frame, timeout=Duration(seconds=0.1))
        except Exception as e:
            self.get_logger().error(f"{colours.RED}Failed to transform pose from {pose.header.frame_id} to {self.planning_frame}: {e}{colours.RESET}")
            return None

    def set_target_pose(self, pose: PoseStamped):
        # callback for incoming target pose messages
        # if new target is significantly different from current, reset pids 
        if self.state in (ServoState.OFF, ServoState.HALTED_ERROR):
            self.get_logger().warn("Servo OFF/HALTED, but saving target pose.", throttle_duration_sec=2.0)
            
        transformed = self._transform_pose_to_planning_frame(pose)
        if transformed is None:
            self.get_logger().error("Could not transform target pose, ignoring.")
            return

        is_new = True
        if self.target_pose is not None:
            pos_dist, ori_dist = pose_distance(self.target_pose.pose, transformed.pose)
            if pos_dist < 0.05 and ori_dist < 0.1:
                is_new = False

        self.target_pose = transformed
        
        if self.state not in (ServoState.PAUSED, ServoState.OFF, ServoState.HALTED_ERROR):
            self.state = ServoState.MOVING
        
        if is_new:
            self.pid_pos.reset()
            self.pid_ori.reset()
            self.prev_total_error = None
            self.error_increasing_count = 0
            self.prev_time = None
            
            self.get_logger().info(
                f"\n\n{'='*50}\n"
                f"  NEW MACRO TARGET POSE RECEIVED\n"
                f"  Position: [{transformed.pose.position.x:.3f}, {transformed.pose.position.y:.3f}, {transformed.pose.position.z:.3f}]\n"
                f"  Frame: {transformed.header.frame_id} (original: {pose.header.frame_id})\n"
                f"{'='*50}\n"
            )

    def get_current_pose(self) -> PoseStamped:
        # uses tf2 to get current pose of end-effector in planning frame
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

    def _control_loop(self):
        # gets current pose -> calculates serror -> checks divergence -> pid -> applies limits -> publishes twist
        if self.state in (ServoState.OFF, ServoState.HALTED_ERROR):
            return
            
        if not self._wait_for_clock():
            return

        if self.target_pose is None or self.state == ServoState.PAUSED:
            if self.state not in (ServoState.IDLE, ServoState.PAUSED):
                self._send_zero_twist()
                self.state = ServoState.IDLE if self.state != ServoState.PAUSED else ServoState.PAUSED
            return

        # gets current pose   
        current_pose = self.get_current_pose()
        if current_pose is None:
            return
            
        # time tracking
        current_time = self.get_clock().now()
        dt = 1.0 / self.config.control_rate
        if self.prev_time is not None:
            dt = (current_time - self.prev_time).nanoseconds / 1e9
            if dt <= 0:
                dt = 1.0 / self.config.control_rate
        self.prev_time = current_time
        
        # calculates error
        pos_error, ori_error = compute_pose_error(current_pose.pose, self.target_pose.pose)
        pos_dist = np.linalg.norm(pos_error)
        ori_dist = np.linalg.norm(ori_error)
        
        # checks if within tolerance
        if pos_dist < self.config.pos_tol and ori_dist < self.config.ori_tol:
            if self.state != ServoState.IDLE:
                self.get_logger().info(f"{colours.GREEN}Target pose reached!{colours.RESET}")
                self._send_zero_twist()
                self.state = ServoState.IDLE
                self.target_pose = None
            return
            
        if self.state != ServoState.DETOUR:
            self.state = ServoState.MOVING
        
        # checks divergence
        # halt if error is increasing for too long
        current_total_error = pos_dist + ori_dist
        if self.prev_total_error is not None:
            if current_total_error - self.prev_total_error > 0.005:
                self.error_increasing_count += 1
                if self.error_increasing_count > self.max_divergence_count:
                    self.get_logger().error(f"ERROR DIVERGING! Stopping motion. Error: {current_total_error:.3f}m", throttle_duration_sec=1.0)
                    self._send_zero_twist()
                    self.target_pose = None
                    self.state = ServoState.IDLE
                    return
            else:
                self.error_increasing_count = 0
        self.prev_total_error = current_total_error
        
        # calculate pid output
        target_linear_vel, p_linear, i_linear, d_linear = self.pid_pos.update(pos_error, dt)
        target_angular_vel, p_angular, i_angular, d_angular = self.pid_ori.update(ori_error, dt)
        
        self.debug.publish_pid_states(pos_error, p_linear, i_linear, d_linear, ori_error, p_angular, i_angular, d_angular)
        
        # velocity speed matching limits and zeroing out near target
        # without this, robot behaved weird when position error >>> orientation error
        # goal is for both movements to take approximately the same time
        current_linear_speed = np.linalg.norm(target_linear_vel)
        if pos_dist < self.config.pos_tol:
            target_linear_vel = np.zeros(3)
            current_linear_speed = 0.0
        elif 0.0 < current_linear_speed < self.config.min_linear_vel:
            target_linear_vel *= (self.config.min_linear_vel / current_linear_speed)
            current_linear_speed = self.config.min_linear_vel
            
        current_rotation_speed = np.linalg.norm(target_angular_vel)
        if ori_dist < self.config.ori_tol:
            target_angular_vel = np.zeros(3)
            current_rotation_speed = 0.0
        elif 0.0 < current_rotation_speed < self.config.min_angular_vel:
            target_angular_vel *= (self.config.min_angular_vel / current_rotation_speed)
            current_rotation_speed = self.config.min_angular_vel

        # linear/angular timeline sync
        if pos_dist > self.config.pos_tol and ori_dist > self.config.ori_tol:
            time_to_target_position = pos_dist / (current_linear_speed + 1e-6)
            time_to_target_rotation = ori_dist / (current_rotation_speed + 1e-6)
            if time_to_target_position < time_to_target_rotation:
                target_linear_vel *= (time_to_target_position / time_to_target_rotation)
                current_linear_speed = np.linalg.norm(target_linear_vel)
            else:
                target_angular_vel *= (time_to_target_rotation / time_to_target_position)
                current_rotation_speed = np.linalg.norm(target_angular_vel)

        lin_scale = self.config.max_linear_vel / current_linear_speed if current_linear_speed > self.config.max_linear_vel else 1.0
        ang_scale = self.config.max_angular_vel / current_rotation_speed if current_rotation_speed > self.config.max_angular_vel else 1.0
        global_scale = min(lin_scale, ang_scale)
        target_linear_vel *= global_scale
        target_angular_vel *= global_scale
        
        # check for singularities
        # detour if necessry (still under decelopment)
        actual_lin_vel = np.linalg.norm(self.pid_pos.get_filtered_derivative())
        actual_ang_vel = np.linalg.norm(self.pid_ori.get_filtered_derivative())
        
        action = self.singularity_guard.update(
            self.state == ServoState.IDLE, self.current_servo_status,
            self.current_linear_vel, self.current_angular_vel, 
            actual_lin_vel, actual_ang_vel
        )
        
        if action == SingularityAction.RESET_ACCUMULATORS:
            self.get_logger().warn(f"{colours.RED}IK FAILURE DETECTED (Robot stuck). Triggering detour & resetting internal state.{colours.RESET}", throttle_duration_sec=1.0)
            self.pid_pos.integral = np.zeros(3)
            self.pid_ori.integral = np.zeros(3)
            self.current_linear_vel = np.zeros(3)
            self.current_angular_vel = np.zeros(3)
            self.state = ServoState.DETOUR
        elif action == SingularityAction.DETOUR:
            target_linear_vel, target_angular_vel = self.singularity_guard.get_detour_velocity(ori_error, ori_dist)
            self.state = ServoState.DETOUR
        else:
            if self.state == ServoState.DETOUR:
                self.state = ServoState.MOVING # End of detour
                
        # acceleration limits
        max_dv_linear = self.config.max_linear_accel * dt
        max_dv_angular = self.config.max_angular_accel * dt
        delta_v_linear = np.clip(target_linear_vel - self.current_linear_vel, -max_dv_linear, max_dv_linear)
        delta_v_angular = np.clip(target_angular_vel - self.current_angular_vel, -max_dv_angular, max_dv_angular)
        
        self.current_linear_vel += delta_v_linear
        self.current_angular_vel += delta_v_angular

        twist_linear = self.current_linear_vel.copy()
        twist_angular = self.current_angular_vel.copy()
            
        # 135-degree correction offset
        if self.frame_correction_R is not None:
            twist_linear = self.frame_correction_R @ twist_linear
            twist_angular = self.frame_correction_R @ twist_angular
        else:
            self.get_logger().warn("Cannot publish twist: frame_correction_R not yet cached.", throttle_duration_sec=2.0)
            return
            
        # create message and publish
        twist = TwistStamped()
        twist.header.frame_id = self.planning_frame
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.twist.linear.x, twist.twist.linear.y, twist.twist.linear.z = twist_linear
        twist.twist.angular.x, twist.twist.angular.y, twist.twist.angular.z = twist_angular
        self.twist_pub.publish(twist)

        # logging output for monitoring
        target_q = self.target_pose.pose.orientation
        curr_q = current_pose.pose.orientation
        self.get_logger().info(
            f"LinVel: [{self.current_linear_vel[0]:.3f}, {self.current_linear_vel[1]:.3f}, {self.current_linear_vel[2]:.3f}] | "
            f"AngVel: [{self.current_angular_vel[0]:.3f}, {self.current_angular_vel[1]:.3f}, {self.current_angular_vel[2]:.3f}] \n"
            f"PosErr: {pos_dist:.3f}m | OriErr: {ori_dist:.3f}rad | "
            f"PosErrVec: [{pos_error[0]:.4f}, {pos_error[1]:.4f}, {pos_error[2]:.4f}] | "
            f"  OriErrVec: [{ori_error[0]:.4f}, {ori_error[1]:.4f}, {ori_error[2]:.4f}] \n "
            f"CurrOri: [{curr_q.x:.3f}, {curr_q.y:.3f}, {curr_q.z:.3f}, {curr_q.w:.3f}] | "
            f"TgtOri: [{target_q.x:.3f}, {target_q.y:.3f}, {target_q.z:.3f}, {target_q.w:.3f}]",
            throttle_duration_sec=0.5
        )

    def _send_zero_twist(self):
        # emergency brake
        # send 0 velovities to both servo and controller multiple times
        NUM_HALT_MSGS = 6
        zero_twist = TwistStamped()
        zero_twist.header.frame_id = self.planning_frame
        zero_velocity = Float64MultiArray()
        zero_velocity.data = [0.0] * 6
        
        for _ in range(NUM_HALT_MSGS):
            zero_twist.header.stamp = self.get_clock().now().to_msg()
            self.twist_pub.publish(zero_twist)
            self.direct_velocity_pub.publish(zero_velocity)
            time.sleep(0.02)
            
        self.current_linear_vel = np.zeros(3)
        self.current_angular_vel = np.zeros(3)
        self.get_logger().info(f"Published {NUM_HALT_MSGS} zero-velocity halt messages")

def main(args=None):
    rclpy.init(args=args)
    node = ServoPoseInterface()
    shutdown_triggered = False
    
    def _signal_handler(sig, frame):
        nonlocal shutdown_triggered
        if shutdown_triggered:
            return
        shutdown_triggered = True
        node.get_logger().info("SIGINT received, performing shutdown...")
        if node.state != ServoState.OFF:
            node.lifecycle.stop()
            node.state = ServoState.OFF
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
            
    signal.signal(signal.SIGINT, _signal_handler)
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not shutdown_triggered:
            if node.state != ServoState.OFF:
                node.get_logger().info("Fallback shutdown path...")
                node.lifecycle.stop()
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

if __name__ == "__main__":
    main()