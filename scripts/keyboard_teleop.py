#!/usr/bin/env python3

import sys
import select
import termios
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from robot40_servo.core_control import ServoClient, GripperClient
from rclpy.signals import SignalHandlerOptions

KEY_BINDINGS = {
    'w': ( 1,  0,  0,  0,  0,  0),
    's': (-1,  0,  0,  0,  0,  0),
    'a': ( 0,  -1,  0,  0,  0,  0),
    'd': ( 0, 1,  0,  0,  0,  0),
    'q': ( 0,  0,  1,  0,  0,  0),
    'e': ( 0,  0, -1,  0,  0,  0),
    'u': ( 0,  0,  0,  1,  0,  0),
    'o': ( 0,  0,  0, -1,  0,  0),
    'j': ( 0,  0,  0,  0,  1,  0),
    'l': ( 0,  0,  0,  0, -1,  0),
    'i': ( 0,  0,  0,  0,  0,  1),
    'k': ( 0,  0,  0,  0,  0, -1),
}


# interface + limits
SPEED_STEP = 0.05
MIN_SPEED = 0.05
MAX_SPEED = 0.5

HELP_TEXT = """
╔═══════════════════════════════════════════════════╗
║         MoveIt Servo — Keyboard Teleop            ║
╠═══════════════════════════════════════════════════╣
║  Translation             Rotation                 ║
║  ──────────              ────────                 ║
║  w / s  — +X / -X       u / o  — +Roll  / -Roll   ║
║  q / e  — +Y / -Y       i / k  — +Pitch / -Pitch  ║
║  a / d  — +Z / -Z       j / l  — +Yaw   / -Yaw    ║
║                                                   ║
║  Speed control                                    ║
║  ─────────────                                    ║
║  1 / 2  — Decrease / Increase linear  speed       ║
║  3 / 4  — Decrease / Increase angular speed       ║
║                                                   ║
║  Space  — E-stop (halt all motion)                ║
║  Ctrl-C — Quit                                    ║
╚═══════════════════════════════════════════════════╝
"""


class KeyboardTeleop(Node):

    # yeah initialise and define params
    def __init__(self):
        super().__init__('keyboard_teleop')

        self.command_frame = 'right_arm_base_link'
        self.linear_scale = 0.1
        self.angular_scale = 0.3
        self.publish_rate = 30.0

        self.servo = ServoClient(self)

        self.twist_pub = self.create_publisher(
            TwistStamped, '/servo_node/delta_twist_cmds', 1
        )

        # make sure we start with zero
        self.cmd = [0.0] * 6

        # save terminal
        self.old_settings = termios.tcgetattr(sys.stdin)

        self.timer = self.create_timer(1.0 / self.publish_rate, self._publish_twist)

        print(HELP_TEXT)
        self._print_speeds()

    # non-blocking key read
    def read_key(self):
        if select.select([sys.stdin], [], [], 0)[0]:
            return sys.stdin.read(1)
        return None

    # process key and update command
    # maybe tbd: use dict
    def process_key(self, key):
        if key in KEY_BINDINGS:
            self.cmd = [float(b) for b in KEY_BINDINGS[key]]
        elif key == ' ':
            self.cmd = [0.0] * 6
        elif key == '1':
            self.linear_scale = max(MIN_SPEED, self.linear_scale - SPEED_STEP)
        elif key == '2':
            self.linear_scale = min(MAX_SPEED, self.linear_scale + SPEED_STEP)
        elif key == '3':
            self.angular_scale = max(MIN_SPEED, self.angular_scale - SPEED_STEP)
        elif key == '4':
            self.angular_scale = min(MAX_SPEED, self.angular_scale + SPEED_STEP)

        if key in ('1', '2', '3', '4'):
            self._print_speeds()

    def _publish_twist(self):
        key = self.read_key()
        while key is not None:
            self.process_key(key)
            key = self.read_key()

        # sends the message including coordinate frame
        # speed = direction * scale
        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = self.command_frame
        twist.twist.linear.x = self.cmd[0] * self.linear_scale
        twist.twist.linear.y = self.cmd[1] * self.linear_scale
        twist.twist.linear.z = self.cmd[2] * self.linear_scale
        twist.twist.angular.x = self.cmd[3] * self.angular_scale
        twist.twist.angular.y = self.cmd[4] * self.angular_scale
        twist.twist.angular.z = self.cmd[5] * self.angular_scale
        self.twist_pub.publish(twist)

    def _print_speeds(self):
        print(
            f'\r  Linear: {self.linear_scale:.2f} m/s  |  '
            f'Angular: {self.angular_scale:.2f} rad/s   ',
            end='', flush=True
        )

def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    
    node = KeyboardTeleop()
    node.servo.set_state(True)
    tty.setcbreak(sys.stdin.fileno())
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, node.old_settings)

        node.servo.set_state(False)
        node.destroy_node()
        
        if rclpy.ok():
            rclpy.shutdown()
            
        print('\nKeyboard teleop stopped.')

if __name__ == '__main__':
    main()