# MoveIt Servo Guide

> **Why this package?** The `robot40_servo` package was created to provide a tailored launch configuration and a simplified Python API wrapper (`ServoClient`) for integrating the standard ROS 2 MoveIt Servo into the Robot40 architecture. It abstracts away the complex parameterization and properly handles controller conflicts between `move_group` and `servo_group`. It is intended to be used for dynamic, real-time control logic—such as visual servoing to track moving objects or closed-loop manipulation tasks—where standard motion planning would be too slow.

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

To ensure that both groups run without conflicts, the Servo controller is disabled by default. To interact with it seamlessly, use the provided `ServoClient` API wrapper from `core_control.py` in your application scripts.

## 3. Client API (`ServoClient`)

Import the client into your custom ROS 2 Python Node and initialize it by passing the `Node` instance (e.g., `self`) as an argument:
```python
from robot40_servo.core_control import ServoClient
from rclpy.node import Node

class MyRobotTaskNode(Node):
    def __init__(self):
        super().__init__('my_robot_task_node')
        # Initialize the client, passing this Node instance
        self.servo = ServoClient(self)
```
*Note: Make sure to declare `robot40_servo` as a dependency in your package's `package.xml`.*
Available functions:

- `set_state(enable: bool)` - Safely activates or deactivates the Servo controller.
  You MUST call `self.servo.set_state(True)` before executing any servo movements, and `self.servo.set_state(False)` immediately when finished. Failure to deactivate the servo state will block standard `move_group` from executing any normal motion plans!

- `pause(pause: bool)` - Pauses Servo, allowing for quick resuming. Usecase: When an object is obscured from the camera for a quick moment, pause the Servo to freeze the arm in place, then resume the movement instead of completely shutting down the hardware controller.

- `move_to_pose(pose: Pose, tolerance: float, timeout: float)` - Automatically formats and publishes the target pose to the Servo interface, and blocks until the robot reaches the target within the specified tolerance.

## 4. Package Structure

To ensure a clean and maintainable architecture, the `robot40_servo` package is structured as follows:

- `robot40_servo/` - Contains the core API (`core_control.py`), lifecycle management (`servo_lifecycle.py`), and the main node implementation (`servo_pose_interface.py`). These components are decoupled from any specific task.
- `scripts/` - Contains executable scripts and task-specific applications utilizing the `ServoClient` API (e.g., `aruco_control.py`, `lego1.py`, `keyboard_teleop.py`).
- `tools/` - Contains various standalone utilities and plotting nodes used for debugging and validating the servo behavior (e.g., `test_pose.py`, `servo_plot.py`).

## 5. Example Use Cases

Move the arm to a specific absolute pose

```python
from geometry_msgs.msg import Pose

# 1. ALWAYS ACTIVATE THE SERVO CONTROLLER FIRST!
self.servo.set_state(True)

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

# 2. ALWAYS DEACTIVATE THE SERVO CONTROLLER WHEN DONE!
self.servo.set_state(False)
```

Move the arm 10 cm in a given Cartesian direction:

```python
from geometry_msgs.msg import Pose
import rclpy

self.servo.set_state(True) # Activate servo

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

self.servo.set_state(False) # Deactivate servo
```

Rotate the arm around the Z-axis:

```python
from geometry_msgs.msg import Pose
from scipy.spatial.transform import Rotation as R
import rclpy

self.servo.set_state(True) # Activate servo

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

self.servo.set_state(False) # Deactivate servo
``` 