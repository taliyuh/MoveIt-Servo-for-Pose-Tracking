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
import sys

class ServoPlotter(Node):
    def __init__(self):
        super().__init__('servo_live_debugger')
        
        self.lock = threading.Lock()
        
        self.times = collections.deque()
        self.pos_err = {ax: collections.deque() for ax in ['x', 'y', 'z']}
        
        self.initial_sign = {'x': None, 'y': None, 'z': None}
        self.crossed_zero = {'x': False, 'y': False, 'z': False}
        self.max_overshoot = {'x': 0.0, 'y': 0.0, 'z': 0.0}
        
        self.cmd_p = {ax: collections.deque() for ax in ['x', 'y', 'z']}
        self.cmd_i = {ax: collections.deque() for ax in ['x', 'y', 'z']}
        self.cmd_d = {ax: collections.deque() for ax in ['x', 'y', 'z']}
        
        # Start time is None until first message arrives
        self.start_time = None
        self.last_print_time = time.time()
        
        namespace = "/servo_pose_interface/debug"
        self.create_subscription(Vector3Stamped, f"{namespace}/pos_error", self.err_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_p", self.p_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_i", self.i_cb, 10)
        self.create_subscription(Vector3Stamped, f"{namespace}/cmd_d", self.d_cb, 10)

    def _process_overshoot(self, axis, val):
        current_sign = 1 if val >= 0 else -1
        if self.initial_sign[axis] is None:
            self.initial_sign[axis] = current_sign
            return
        if not self.crossed_zero[axis]:
            if current_sign != self.initial_sign[axis]:
                self.crossed_zero[axis] = True
        if self.crossed_zero[axis]:
            if abs(val) > self.max_overshoot[axis]:
                self.max_overshoot[axis] = abs(val)

    def err_cb(self, msg):
        with self.lock:
            # Pinned Start Logic
            if self.start_time is None:
                self.start_time = time.time()
            
            self.times.append(time.time() - self.start_time)
            for ax in ['x', 'y', 'z']:
                val = getattr(msg.vector, ax)
                self.pos_err[ax].append(val)
                self._process_overshoot(ax, val)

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
    ros_node = ServoPlotter()
    
    # Use a flag to stop the thread
    stop_event = threading.Event()

    def ros_spin():
        while rclpy.ok() and not stop_event.is_set():
            rclpy.spin_once(ros_node, timeout_sec=0.1)

    spin_thread = threading.Thread(target=ros_spin)
    spin_thread.start()

    fig, axs = plt.subplots(2, 2, figsize=(14, 10))
    fig.canvas.manager.set_window_title('UR5 Servo PID Debugger')
    
    # Signal handler for clean CTRL+C
    def signal_handler(sig, frame):
        print("\nShutting down...")
        stop_event.set()
        plt.close('all')
    
    signal.signal(signal.SIGINT, signal_handler)

    def update(frame):
        if stop_event.is_set():
            return

        with ros_node.lock:
            if not ros_node.times: return
            t = list(ros_node.times)
            errs = {ax: list(ros_node.pos_err[ax]) for ax in ['x', 'y', 'z']}
            cp = {ax: list(ros_node.cmd_p[ax]) for ax in ['x', 'y', 'z']}
            ci = {ax: list(ros_node.cmd_i[ax]) for ax in ['x', 'y', 'z']}
            cd = {ax: list(ros_node.cmd_d[ax]) for ax in ['x', 'y', 'z']}
            ov = ros_node.max_overshoot
            cz = ros_node.crossed_zero

        for ax in axs.flat: ax.clear()

        # Plot 1: Errors
        ax_err = axs[0, 0]
        ax_err.set_title("Position Error (m)")
        ml = min(len(t), len(errs['x']), len(errs['y']), len(errs['z']))
        ax_err.plot(t[:ml], errs['x'][:ml], label='X', color='red', alpha=0.5)
        ax_err.plot(t[:ml], errs['y'][:ml], label='Y', color='green', alpha=0.5)
        ax_err.plot(t[:ml], errs['z'][:ml], label='Z', color='blue', linewidth=1.5)
        ax_err.axhline(0, color='black', linestyle='--')
        ax_err.legend(loc='upper right'); ax_err.grid(True)

        # Plot PID Commands
        def plot_pid(ax, axis_name, p, i, d, color_main):
            ax.set_title(f"{axis_name.upper()} Command (m/s)")
            lp = min(len(t), len(p), len(i), len(d))
            ax.plot(t[:lp], p[:lp], label='P', color=color_main)
            ax.plot(t[:lp], i[:lp], label='I', color='orange', linestyle='--')
            ax.plot(t[:lp], d[:lp], label='D', color='gray', alpha=0.4)
            ax.axhline(0, color='black', linestyle='--')
            ax.legend(loc='upper right'); ax.grid(True)

        plot_pid(axs[0, 1], 'X', cp['x'], ci['x'], cd['x'], 'red')
        plot_pid(axs[1, 0], 'Y', cp['y'], ci['y'], cd['y'], 'green')
        plot_pid(axs[1, 1], 'Z', cp['z'], ci['z'], cd['z'], 'blue')

        plt.tight_layout()
            
        curr = time.time()
        if curr - ros_node.last_print_time >= 1.0:
            ros_node.last_print_time = curr
            print(f"\rOvershoot [m] -> X: {ov['x'] if cz['x'] else 0:.4f} | Y: {ov['y'] if cz['y'] else 0:.4f} | Z: {ov['z'] if cz['z'] else 0:.4f}", end="\n")

    ani = FuncAnimation(fig, update, interval=100, cache_frame_data=False) 
    
    try:
        plt.show()
    except Exception:
        pass
    finally:
        stop_event.set()
        spin_thread.join()
        ros_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()