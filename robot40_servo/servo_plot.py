#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import threading
import collections
import time

class ServoPlotter(Node):
    def __init__(self):
        super().__init__('servo_live_debugger')
        
        self.lock = threading.Lock()
        
        self.times = collections.deque()
        self.pos_err = {'x': collections.deque(),
                        'y': collections.deque(),
                        'z': collections.deque()}
        
        # Track overshoot states
        self.initial_sign = {'x': None, 'y': None, 'z': None}
        self.crossed_zero = {'x': False, 'y': False, 'z': False}
        self.max_overshoot = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        
        # Storage for Z-axis PID commands
        self.cmd_p = {'z': collections.deque()}
        self.cmd_i = {'z': collections.deque()}
        self.cmd_d = {'z': collections.deque()}
        
        self.start_time = time.time()
        self.last_print_time = time.time()
        
        # Subscriptions
        namespace = "/servo_pose_interface/debug"
        self.create_subscription(Vector3Stamped, f"{namespace}/pos_error", self.err_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_p", self.p_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_i", self.i_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_d", self.d_cb, 10)

    def _process_overshoot(self, axis, val):
        # Determine current sign (using 1 for positive/zero, -1 for negative)
        current_sign = 1 if val >= 0 else -1

        # 1. Initialize the starting sign if we haven't yet
        if self.initial_sign[axis] is None:
            self.initial_sign[axis] = current_sign
            return

        # 2. Check if the error has crossed zero
        if not self.crossed_zero[axis]:
            if current_sign != self.initial_sign[axis]:
                self.crossed_zero[axis] = True
        
        # 3. If it has crossed zero, track the maximum absolute error (overshoot)
        if self.crossed_zero[axis]:
            if abs(val) > self.max_overshoot[axis]:
                self.max_overshoot[axis] = abs(val)

    def err_cb(self, msg):
        with self.lock:
            self.times.append(time.time() - self.start_time)
            self.pos_err['x'].append(msg.vector.x)
            self.pos_err['y'].append(msg.vector.y)
            self.pos_err['z'].append(msg.vector.z)

            # Process overshoot logic using zero-crossing detection
            self._process_overshoot('x', msg.vector.x)
            self._process_overshoot('y', msg.vector.y)
            self._process_overshoot('z', msg.vector.z)

    def p_cb(self, msg): 
        with self.lock: 
            self.cmd_p['z'].append(msg.vector.z)
            
    def i_cb(self, msg): 
        with self.lock: 
            self.cmd_i['z'].append(msg.vector.z)
            
    def d_cb(self, msg): 
        with self.lock: 
            self.cmd_d['z'].append(msg.vector.z)

def main(args=None):
    rclpy.init(args=args)
    ros_node = ServoPlotter()
    
    spin_thread = threading.Thread(target=rclpy.spin, args=(ros_node,))
    spin_thread.start()

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 8))
    fig.canvas.manager.set_window_title('UR5 Servo PID Tuning Debugger (Z-Axis)')
    
    def update(frame):
        ax1.clear()
        ax2.clear()
        
        with ros_node.lock:
            if not ros_node.times:
                return
                
            t = list(ros_node.times)
            err_x = list(ros_node.pos_err['x'])
            err_y = list(ros_node.pos_err['y'])
            err_z = list(ros_node.pos_err['z'])
            
            # Extract Z data
            p_z = list(ros_node.cmd_p['z'])
            i_z = list(ros_node.cmd_i['z'])
            d_z = list(ros_node.cmd_d['z'])
            
            # Safely grab the current max overshoots and zero-crossing states
            max_x = ros_node.max_overshoot['x']
            max_y = ros_node.max_overshoot['y']
            max_z = ros_node.max_overshoot['z']
            crossed_x = ros_node.crossed_zero['x']
            crossed_y = ros_node.crossed_zero['y']
            crossed_z = ros_node.crossed_zero['z']

        # --- Plot 1: Position Errors ---
        min_len_err = min(len(t), len(err_x), len(err_y), len(err_z))
        if min_len_err > 0:
            ax1.set_title("Position Error (m)")
            ax1.plot(t[:min_len_err], err_x[:min_len_err], label='Error X', color='red', alpha=0.3)
            ax1.plot(t[:min_len_err], err_y[:min_len_err], label='Error Y', color='green', alpha=0.3)
            ax1.plot(t[:min_len_err], err_z[:min_len_err], label='Error Z', color='blue', linewidth=2)
            ax1.axhline(0, color='black', linestyle='--', linewidth=0.8)
            ax1.legend(loc='upper right')
            ax1.grid(True)

        # --- Plot 2: PID Breakdown (Z-Axis) ---
        min_len_cmd = min(len(t), len(p_z), len(i_z), len(d_z))
        if min_len_cmd > 0:
            ax2.set_title("Z-Axis Velocity Command Breakdown (m/s)")
            ax2.plot(t[:min_len_cmd], p_z[:min_len_cmd], label='P Term (Z)', color='purple')
            ax2.plot(t[:min_len_cmd], i_z[:min_len_cmd], label='I Term (Z)', color='orange')
            ax2.plot(t[:min_len_cmd], d_z[:min_len_cmd], label='D Term (Z)', color='brown')
            ax2.axhline(0, color='black', linestyle='--', linewidth=0.8)
            ax2.legend(loc='upper right')
            ax2.grid(True)
            
        # --- Terminal Output: Max Overshoot ---
        current_time = time.time()
        if current_time - ros_node.last_print_time >= 1.0:
            ros_node.last_print_time = current_time
            print("\n" + "="*45)
            print(f" MAXIMUM OVERSHOOT")
            print("="*45)
            
            def format_overshoot(val, crossed):
                return f"{val:.6f} m" if crossed else "Waiting for zero-crossing..."
                
            print(f"  X-Axis: {format_overshoot(max_x, crossed_x)}")
            print(f"  Y-Axis: {format_overshoot(max_y, crossed_y)}")
            print(f"  Z-Axis: {format_overshoot(max_z, crossed_z)}")
            print("="*45)

    ani = FuncAnimation(fig, update, interval=50) 
    
    try:
        plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()
        spin_thread.join()

if __name__ == '__main__':
    main()