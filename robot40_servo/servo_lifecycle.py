import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import SwitchController
from std_srvs.srv import SetBool, Trigger

# reasoning behing this architecture:
# solving shutdown race rondition, non-blocking startup, and clean separation from control logic

# flow:
# on start:
# 1. main script calls lifecycle.start()
# 2. SwitchController service is called in the background
# 3. once switch is done, triggers the callback to start the servo
# 4. when servo successfull, triggers final callback

# on stop:
# 1. main script calls lifecycle.stop()
# 2. send zero velocities
# 3. call stop_servo and freeze the script
# 4. call switch_controller and freeze the script
# 5. shutdown complete

class ServoLifecycle:
    # responsible for startup and shutdown sequence of servo and control
    def __init__(self, node: Node, servo_controller_name: str, 
                 start_callback, send_zero_twist_fn):
        self.node = node
        self.servo_controller_name = servo_controller_name
        self.on_started = start_callback
        self.send_zero_twist_fn = send_zero_twist_fn
        
        # clients
        self.switch_client = node.create_client(SwitchController, "/controller_manager/switch_controller")
        self.servo_start_client = node.create_client(Trigger, "/servo_node/start_servo")
        self.servo_pause_client = node.create_client(SetBool, "/servo_node/pause_servo")
        
    def start(self) -> bool:
        # starts the asynchronous startup
        # checks if required services are online, then sends the switch controller request
        if not self.switch_client.wait_for_service(timeout_sec=5.0):
            self.node.get_logger().error("Controller switch service not available")
            return False
        if not self.servo_start_client.wait_for_service(timeout_sec=5.0):
            self.node.get_logger().error("Servo start_servo service not available")
            return False
            
        self.node.get_logger().info(f"Switching to {self.servo_controller_name}...")
        req = SwitchController.Request()
        req.deactivate_controllers = ["scaled_joint_trajectory_controller"]
        req.activate_controllers = [self.servo_controller_name]
        req.strictness = 1

        future = self.switch_client.call_async(req)
        future.add_done_callback(self._on_switch_done)
        return True

    # next 3 functiosn are callbacks for the asynchronous startup sequence
    def _on_switch_done(self, future):
        try:
            resultat = future.result()
            if not resultat.ok:
                self.node.get_logger().error("Failed to switch controllers")
                return
            self.node.get_logger().info("Controllers switched. Starting Servo in TWIST mode...")
            if self.servo_pause_client.service_is_ready():
                unpause_req = SetBool.Request()
                unpause_req.data = False
                self.servo_pause_client.call_async(unpause_req)
            self._send_servo_start_reqest()
        except Exception as e:
            self.node.get_logger().error(f"Switch service call failed: {e}")

    def _send_servo_start_reqest(self):
        req = Trigger.Request()
        future = self.servo_start_client.call_async(req)
        future.add_done_callback(self._on_servo_start_done)

    def _on_servo_start_done(self, future):
        try:
            res = future.result()
            if not res.success:
                self.node.get_logger().error("Failed to start servo or switch command type")
                return
            self.node.get_logger().info("Servo started successfully in TWIST mode")
            self.on_started()
        except Exception as e:
            self.node.get_logger().error(f"Servo start service call failed: {e}")

    def stop(self):
        # emegency brake of the robot
        # fires 3  steps in sequence to lock robot down
        self.node.get_logger().info("=== STOP SERVO: Beginning shutdown sequence ===")
        
        # 1. send zeroo velocities to immediately stop the robot
        self.node.get_logger().info("[1/3] Flushing zero velocities...")
        self.send_zero_twist_fn()
        
        # 2. stop moveit servo
        self.node.get_logger().info("[2/3] Stopping MoveIt Servo...")
        self._stop_moveit_servo()
        
        # 3. switch controllers back
        self.node.get_logger().info("[3/3] Switching to trajectory controller...")
        self._switch_to_trajectory_controller()
        self.node.get_logger().info("=== STOP SERVO: Shutdown complete ===")

    # helper functions for stop sequence
    # synchrounous 
    def _stop_moveit_servo(self):
        if not self.servo_pause_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn("pause_servo service not available, skipping")
            return
        
        req = SetBool.Request()
        req.data = True
        self.servo_pause_client.call_async(req)
        self.node.get_logger().info("MoveIt Servo pause requested")
            
        self.send_zero_twist_fn()

    def _switch_to_trajectory_controller(self):
        if not self.switch_client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().error("Controller switch service not available!")
            return
        
        req = SwitchController.Request()
        req.deactivate_controllers = [self.servo_controller_name]
        req.activate_controllers = ["scaled_joint_trajectory_controller"]
        req.strictness = 1
        
        self.switch_client.call_async(req)
        self.node.get_logger().info("Controller switch requested back to trajectory controller")
