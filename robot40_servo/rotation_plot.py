#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Vector3Stamped
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import threading
import collections
import time
import signal

class ServoOrientationPlotter(Node):
    def __init__(self):
        super().__init__('servo_orientation_debugger')
        
        self.lock = threading.Lock()
        
        # Data storage
        self.times = collections.deque(maxlen=1000)
        self.ori_err = {ax: collections.deque(maxlen=1000) for ax in ['x', 'y', 'z']}
        self.cmd_p = {ax: collections.deque(maxlen=1000) for ax in ['x', 'y', 'z']}
        self.cmd_i = {ax: collections.deque(maxlen=1000) for ax in ['x', 'y', 'z']}
        self.cmd_d = {ax: collections.deque(maxlen=1000) for ax in ['x', 'y', 'z']}
        
        self.start_time = None
        self.msg_count = 0
        
        # TOPIC CONFIGURATION - Matches your 'ros2 topic list' output
        namespace = "/servo_pose_interface/debug"
        
        self.get_logger().info(f"Subscribing to orientation topics in: {namespace}")
        
        self.create_subscription(Vector3Stamped, f"{namespace}/ori_error", self.err_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/ori_cmd_p", self.p_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/ori_cmd_i", self.i_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/ori_cmd_d", self.d_cb, 10)

    def err_cb(self, msg):
        with self.lock:
            if self.start_time is None:
                self.start_time = time.time()
            self.times.append(time.time() - self.start_time)
            self.ori_err['x'].append(msg.vector.x)
            self.ori_err['y'].append(msg.vector.y)
            self.ori_err['z'].append(msg.vector.z)
            self.msg_count += 1

    def p_cb(self, msg): 
        with self.lock:
            for ax in ['x', 'y', 'z']: self.cmd_p[ax].append(getattr(msg.vector, ax))
            
    def i_cb(self, msg): 
        with self.lock: 
            for ax in ['x', 'y', 'z']: self.cmd_i[ax].append(getattr(msg.vector, ax))
            
    def d_cb(self, msg): 
        with self.lock: 
            for ax in ['x', 'y', 'z']: self.cmd_d[ax].append(getattr(msg.vector, ax))

def main(args=None):
    rclpy.init(args=args)
    ros_node = ServoOrientationPlotter()
    
    stop_event = threading.Event()
    def ros_spin():
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(ros_node, timeout_sec=0.1)

    spin_thread = threading.Thread(target=ros_spin, daemon=True)
    spin_thread.start()

    fig, axs = plt.subplots(2, 2, figsize=(12, 8))
    fig.canvas.manager.set_window_title('UR5 Orientation Debugger')
    
    def update(frame):
        with ros_node.lock:
            if not ros_node.times:
                for ax in axs.flat:
                    ax.clear()
                    ax.text(0.5, 0.5, 'Waiting for Orientation Data...', ha='center')
                return

            t = list(ros_node.times)
            errs = {ax: list(ros_node.ori_err[ax]) for ax in ['x', 'y', 'z']}
            cp = {ax: list(ros_node.cmd_p[ax]) for ax in ['x', 'y', 'z']}
            ci = {ax: list(ros_node.cmd_i[ax]) for ax in ['x', 'y', 'z']}
            cd = {ax: list(ros_node.cmd_d[ax]) for ax in ['x', 'y', 'z']}

        for ax in axs.flat: ax.clear()

        ax_err = axs[0, 0]
        ml = min(len(t), len(errs['x']))
        ax_err.plot(t[:ml], errs['x'][:ml], label='Roll (X)', color='red')
        ax_err.plot(t[:ml], errs['y'][:ml], label='Pitch (Y)', color='green')
        ax_err.plot(t[:ml], errs['z'][:ml], label='Yaw (Z)', color='blue')
        ax_err.set_title("Orientation Error (rad)")
        ax_err.legend(); ax_err.grid(True)

        def plot_pid(ax, title, p, i, d, color):
            lp = min(len(t), len(p), len(i), len(d))
            ax.plot(t[:lp], p[:lp], label='P', color=color)
            ax.plot(t[:lp], i[:lp], label='I', color='orange', alpha=0.5)
            ax.plot(t[:lp], d[:lp], label='D', color='gray', linestyle='--')
            ax.set_title(title)
            ax.grid(True); ax.legend()

        plot_pid(axs[0, 1], "X-Angular Cmd (rad/s)", cp['x'], ci['x'], cd['x'], 'red')
        plot_pid(axs[1, 0], "Y-Angular Cmd (rad/s)", cp['y'], ci['y'], cd['y'], 'green')
        plot_pid(axs[1, 1], "Z-Angular Cmd (rad/s)", cp['z'], ci['z'], cd['z'], 'blue')
        plt.tight_layout()

    ani = FuncAnimation(fig, update, interval=100)
    
    try:
        plt.show()
    finally:
        stop_event.set()
        spin_thread.join()
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()