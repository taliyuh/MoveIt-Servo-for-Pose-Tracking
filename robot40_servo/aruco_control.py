#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import TwistStamped

from cv_bridge import CvBridge, CvBridgeError
import cv2
import numpy as np
import time

class ArucoControl(Node):
    def __init__(self):
        super().__init__('aruco_control')

        self.cmd_topic = '/servo_node/delta_twist_cmds'
        self.camera_topic = '/azure_wrist/image_raw' # change if needed
        self.target_frame = 'right_arm_tool0'
        self.deadzone = 4 # center tolerance 
        self.speed_limit = 2.5
        self.kp = 0.01 # p controller is sufficient

        self.latest_twist = [0.0] * 6

        # publishers & subscribers
        self.subscription = self.create_subscription(
            Image, self.camera_topic, self.listener_callback, 10)
        self.joint_publisher = self.create_publisher(TwistStamped, self.cmd_topic, 1)

        self.bridge = CvBridge()
        self.aruco_dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        
        # change syntax based on if modern opencv or not
        self.aruco_parameters = getattr(cv2.aruco, 'DetectorParameters', getattr(cv2.aruco, 'DetectorParameters_create', None))()

        # target control loop frequency_x
        # does not make sense to make it higher than camera fps
        self.publish_rate = 30.0
        self.timer = self.create_timer(1.0 / self.publish_rate, self._publish_twist)

        self.last_time = time.time()
        self.frame_count = 0
        self.last_image_time = time.time()

        self.get_logger().info("aruco control started")
        self.get_logger().info("=" * 50)

    # whenever new camera frame:
    def listener_callback(self, image_data):
        # fps calculation
        current_time = time.time()
        self.last_image_time = current_time
        self.frame_count += 1
        elapsed = current_time - self.last_time
        if elapsed > 1.0:
            fps = self.frame_count / elapsed
            self.get_logger().info(f"Camera Rate: {fps:.2f} Hz")
            self.last_time = current_time
            self.frame_count = 0

        # attempt to convert ros to opencv
        try:
            cv_image = self.bridge.imgmsg_to_cv2(image_data, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f"CvBridge Error: {e}")
            return

        # aruco logic
        corners, ids, _ = cv2.aruco.detectMarkers(
            cv_image, self.aruco_dictionary, parameters=self.aruco_parameters)
        h, w, _ = cv_image.shape
        center_x, center_y =  w / 2.0, h / 2.0

        # by default
        lx, ly = 0.0, 0.0
        offset_x, offset_y = 0.0, 0.0
        status_color = (0, 0, 255)
        status_text = "STOP"

        if ids is not None:
            c = corners[0][0]
            # detect position of marker in image, calculate offset
            marker_x = np.mean(c[:, 0])
            marker_y = np.mean(c[:, 1])
            
            # FIXED: Correctly match X with X, and Y with Y
            offset_x = marker_x - center_x
            offset_y = marker_y - center_y

            # x control
            if abs(offset_x) > self.deadzone:
                lx = offset_x * self.kp
                lx = np.clip(lx, -self.speed_limit, self.speed_limit)

            # y control
            if abs(offset_y) > self.deadzone:
                ly = offset_y * self.kp
                ly = np.clip(ly, -self.speed_limit, self.speed_limit)

            status_text = f"tracking (lx={lx:.2f}, ly={ly:.2f})"

            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
            cv2.line(cv_image, (int(center_x), int(center_y)),
                     (int(marker_x), int(marker_y)), (255, 0, 0), 2)

            # logging
            self.get_logger().info(
                f"Action: '{status_text}' | Cmd: lx={lx:.3f}, ly={ly:.3f} | "
                f"Offset: ({offset_x:.1f}, {offset_y:.1f})",
                throttle_duration_sec=0.5)

            if lx != 0 or ly != 0:
                status_color = (0, 255, 0)

        self.latest_twist = [lx, ly] + [0.0] * 4

        # interface
        offset_status = f"Offset: ({offset_x:.1f}, {offset_y:.1f})"
        cv2.putText(cv_image, f"Status: {offset_status}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, status_color, 2)
        cv2.imshow("Aruco Diagnostic", cv_image)
        cv2.waitKey(1)

    def _publish_twist(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.target_frame
        # STOP when camera lags
        vals = [0.0]*6 if (self.get_clock().now().nanoseconds / 1e9) - self.last_image_time > 0.2 else self.latest_twist
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z = vals[:3]
        msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z = vals[3:]
        self.joint_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = ArucoControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        try:
            node.destroy_node()
        except:
            pass
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()