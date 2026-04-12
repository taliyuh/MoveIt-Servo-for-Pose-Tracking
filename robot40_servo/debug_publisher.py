from typing import Any
from rclpy.node import Node
from rclpy.time import Time
from geometry_msgs.msg import Vector3Stamped

# this script is responsible for publishing internal states of pid
# useful for debugging and visualisation
# utilised by scripts @ /scripts

class DebugPublisher:
    def __init__(self, node: Node, planning_frame: str):
        self.node = node
        self.frame_id = planning_frame
        
        # position pids
        self.pos_err_pub = node.create_publisher(Vector3Stamped, "~/debug/pos_error", 1)
        self.cmd_p_pub   = node.create_publisher(Vector3Stamped, "~/debug/cmd_p", 1)
        self.cmd_i_pub   = node.create_publisher(Vector3Stamped, "~/debug/cmd_i", 1)
        self.cmd_d_pub   = node.create_publisher(Vector3Stamped, "~/debug/cmd_d", 1)
        
        # orientation pids
        self.ori_err_pub     = node.create_publisher(Vector3Stamped, "~/debug/ori_error", 1)
        self.ori_cmd_p_pub   = node.create_publisher(Vector3Stamped, "~/debug/ori_cmd_p", 1)
        self.ori_cmd_i_pub   = node.create_publisher(Vector3Stamped, "~/debug/ori_cmd_i", 1)
        self.ori_cmd_d_pub   = node.create_publisher(Vector3Stamped, "~/debug/ori_cmd_d", 1)

    def _publish_vector(self, publisher, vector: list, stamp: Time):
        msg = Vector3Stamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.vector.x = float(vector[0])
        msg.vector.y = float(vector[1])
        msg.vector.z = float(vector[2])
        publisher.publish(msg)

    def publish_pid_states(self, 
                           pos_error, p_lin, i_lin, d_lin, 
                           ori_error, p_ang, i_ang, d_ang):
        
        now = self.node.get_clock().now().to_msg()
        
        self._publish_vector(self.pos_err_pub, pos_error, now)
        self._publish_vector(self.cmd_p_pub, p_lin, now)
        self._publish_vector(self.cmd_i_pub, i_lin, now)
        self._publish_vector(self.cmd_d_pub, d_lin, now)
        
        self._publish_vector(self.ori_err_pub, ori_error, now)
        self._publish_vector(self.ori_cmd_p_pub, p_ang, now)
        self._publish_vector(self.ori_cmd_i_pub, i_ang, now)
        self._publish_vector(self.ori_cmd_d_pub, d_ang, now)
