# MoveIt Servo Guide

## 1. Introduction

MoveIt Servo is a ROS 2 package for real-time, low-latency control of a robot arm. 
MoveIt Servo offers an advantage over standard MoveIt in dynamic tasks, e.g., where objects in the workspace are constantly moving.

MoveIt Servo utilizes the `forward_velocity_controller` to execute robot movements.

The recommended flow is to move the arm close to its taskspace with the standard `move_group` (macro-movements) and then to control it dynamically via the Servo interface (micro-movements).

## 2. Running Servo

In order to achieve the best results, launch both `move_group` and `servo_group`, either on the real robot or in Gazebo:
```bash
ros2 launch robot40_right_ur5_moveit_config move_group.launch.py
ros2 launch robot40_servo servo.launch.py
```

The core node subscribes to `/servo_pose_interface/target_pose`, expecting standard `geometry_msgs.msg.PoseStamped` messages.

To ensure that both groups run without conflicts, the Servo controller is disabled by default. To interact with it seamlessly, use the provided ServoClient API wrapper `from core_control.py` in your application scripts.

## 3. Client API (`ServoClient`)

Import the client into your node and initialize it:
```bash
from robot40_servo.core_control import ServoClient
self.servo = ServoClient(self)
```
Available functions:

- `set_state(enable: bool)` - Safely activates or deactivates the Servo controller. Include `self.servo.set_state(True)` at the beginning of your task sequence `and self.servo.set_state(False)` at the end.

- `pause(pause: bool)` - Pauses Servo, allowing for quick resuming. Usecase: When an object is obscured from the camera for a quick moment, pause the Servo to freeze the arm in place, then resume the movement instead of completely shutting down the hardware controller.

- `move_to_pose(pose: Pose, tolerance: float, timeout: float)` - Automatically formats and publishes the target pose to the Servo interface, and blocks until the robot reaches the target within the specified tolerance.

## 4. Launch File



## 5. Example Use Cases

Move the arm to a specific absolute pose

```bash
from geometry_msgs.msg import Pose

# Create a standard Pose message (the API wrapper handles the Stamped headers)
msg = Pose()

# Object is at Z = 0.1m, but we want the gripper 10cm above it
msg.position.x = object_x
msg.position.y = object_y
msg.position.z = object_z + 0.10  # Grasp offset!

# Orientation pointing straight down at the object
msg.orientation.x = 0.0
msg.orientation.y = 1.0
msg.orientation.z = 0.0
msg.orientation.w = 0.0

# Send the command via the API
self.servo.move_to_pose(msg)
```

Move the arm 10 cm in a given Cartesian direction:

```bash
from geometry_msgs.msg import Pose
import rclpy

# Get current pose from TF buffer
t = self.tf_buffer.lookup_transform('base_link', 'right_arm_tool0', rclpy.time.Time())
        
pose = Pose()

# Modify the translation component (e.g., move down 10cm)
pose.position.x = t.transform.translation.x
pose.position.y = t.transform.translation.y 
pose.position.z = t.transform.translation.z - 0.10

# Keep the current orientation
pose.orientation = t.transform.rotation

# Send the command via the API
self.servo.move_to_pose(pose)
```

Rotate the arm around the Z-axis:

```bash
from geometry_msgs.msg import Pose
from scipy.spatial.transform import Rotation as R
import rclpy

# Get current pose from TF buffer
t = self.tf_buffer.lookup_transform('base_link', 'right_arm_tool0', rclpy.time.Time())
        
pose = Pose()

# Keep the current translation component
pose.position.x = t.transform.translation.x
pose.position.y = t.transform.translation.y
pose.position.z = t.transform.translation.z

# Extract current quaternion
current_quat = [
    t.transform.rotation.x,
    t.transform.rotation.y,
    t.transform.rotation.z,
    t.transform.rotation.w
]

r_current = R.from_quat(current_quat) 

# Select the axis and the angle (e.g., 15 degrees around Z)
r_offset = R.from_euler('z', 15, degrees=True)

# Perform the rotation around the TOOL axis
r_target = r_current * r_offset

# Alternatively, you may rotate around the WORLD axis by swapping the order:
# r_target = r_offset * r_current
        
new_quat = r_target.as_quat() # Returns [x, y, z, w]

# Apply the new orientation
pose.orientation.x = new_quat[0]
pose.orientation.y = new_quat[1]
pose.orientation.z = new_quat[2]
pose.orientation.w = new_quat[3]

# Send the command via the API
self.servo.move_to_pose(pose)
``` 