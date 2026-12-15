Robotic Arm – ROS 2, Gazebo & Autonomous Pick-and-Place

1. Project Overview

A 4-DOF robotic arm developed using ROS 2 Jazzy, integrating simulation, hardware control, kinematics, and autonomous pick-and-place functionality.

The project includes:

* URDF/Xacro robot description.
* Gazebo simulation.
* RViz2 visualization.
* ROS 2 JointTrajectory control.
* Python trajectory GUI.
* Arduino Uno hardware bridge.
* Forward Kinematics (FK).
* Inverse Kinematics (IK).
* ROS 2 custom Action Interface.
* Autonomous Pick-and-Place Action Server.
* Real-time action feedback and goal cancellation.

Hardware Note: The simulation supports four joints. The current physical prototype uses two servo motors connected to joint1 and joint2. Joints 3 and 4 are simulated only.

Gripper Note: The gripper open/close operations are currently implemented as software placeholders. No physical gripper actuator is connected.

2. Robot Specifications

Robot Dimensions

Component	Dimension
Base Height	7.1 cm
Link 1	10 cm
Link 2	12.8 cm
Link 3	7 cm
End Effector	11 cm

Degrees of Freedom

* 4 revolute joints.
* Joint 1: Base rotation.
* Joints 2–4: Arm movement.
* Joint limits: -90° to +90°.

3. Software Requirements

* Ubuntu 24.04
* ROS 2 Jazzy
* Gazebo
* RViz2
* Python 3
* colcon
* pyserial
* Arduino IDE

4. Workspace Structure

```text
dms_lab2_ws/
├── firmware/
│   └── arduino/
│       └── arm_servos.ino
│
├── src/
│   ├── arm_control/
│   │   ├── arm_control/
│   │   │   ├── __init__.py
│   │   │   ├── hardware_bridge.py
│   │   │   ├── kinematics.py
│   │   │   ├── pick_and_place_server.py
│   │   │   ├── test_cancel.py
│   │   │   ├── trajectory_demo.py
│   │   │   └── trajectory_gui.py
│   │   ├── resource/
│   │   │   └── arm_control
│   │   ├── package.xml
│   │   ├── setup.cfg
│   │   └── setup.py
│   │
│   ├── arm_description/
│   │   ├── config/
│   │   │   └── ros2_controllers.yaml
│   │   ├── launch/
│   │   │   └── simulation.launch.py
│   │   ├── rviz/
│   │   │   └── arm.rviz
│   │   ├── urdf/
│   │   │   └── robot_arm.urdf.xacro
│   │   ├── worlds/
│   │   │   └── empty.sdf
│   │   ├── CMakeLists.txt
│   │   └── package.xml
│   │
│   └── arm_interfaces/
│       ├── action/
│       │   └── PickAndPlace.action
│       ├── include/
│       │   └── arm_interfaces/
│       ├── src/
│       ├── CMakeLists.txt
│       └── package.xml
│
└── README.md
```

5. Build Instructions

cd ~/dms_lab2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

6. Running the Simulation

Open a terminal:

cd ~/dms_lab2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch arm_description simulation.launch.py

This launches:

* Gazebo simulation.
* Robot State Publisher.
* RViz2 visualization.
* Joint State Broadcaster.
* Joint Trajectory Controller.

Important: Run only one simulation instance at a time.

7. Running the Control Nodes

Terminal 2 – Hardware Bridge

cd ~/dms_lab2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_control hardware_bridge

Terminal 3 – Trajectory GUI

cd ~/dms_lab2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_control trajectory_gui

Move the GUI sliders to control the simulated arm and the two physical servo motors.

8. Kinematics

The project implements Forward and Inverse Kinematics for the 4-DOF robotic arm.

Forward Kinematics (FK)

Calculates the end-effector position and orientation from the current joint angles.

Inverse Kinematics (IK)

Calculates the required joint angles to reach a target end-effector position and orientation.

The implementation supports:

* Multiple inverse kinematics solutions.
* Elbow-up and elbow-down configurations.
* Joint limit validation.
* Unreachable target detection.
* Quaternion orientation handling.
* Solution selection based on the current joint configuration.

Implementation:

arm_control/arm_control/kinematics.py

9. Autonomous Pick-and-Place

The project implements an autonomous Pick-and-Place system using a custom ROS 2 Action Server.

Custom Action Interface

Action definition:

arm_interfaces/action/PickAndPlace.action

Goal:

geometry_msgs/Pose pick_pose
geometry_msgs/Pose drop_pose

Result:

bool success

Feedback:

int32 distance
int8 status

Action Server

Action name:

/pick_and_place

The server communicates with:

/arm_controller/follow_joint_trajectory

It uses the current joint states, calculates the required IK solutions, and sends trajectory goals to the joint trajectory controller.

Pick-and-Place State Machine

Status	Operation
0	Moving to pick position
1	Gripping
2	Moving to drop position
3	Dropping

The action server provides:

* Feedback containing the distance to the target in millimeters.
* Goal success or failure reporting.
* Unreachable target handling.
* Invalid orientation handling.
* Goal cancellation.
* Cancellation propagation to the trajectory controller.

Implementation:

arm_control/arm_control/pick_and_place_server.py

10. Testing Pick-and-Place

Start the simulation first, then open another terminal and run:

cd ~/dms_lab2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run arm_control pick_and_place_server

Check available actions:

ros2 action list -t

Example Pick-and-Place Goal

ros2 action send_goal -f /pick_and_place \
arm_interfaces/action/PickAndPlace \
"{pick_pose: {position: {x: 0.2, y: 0.0, z: 0.2}, orientation: {x: 0.0, y: -0.5, z: 0.0, w: 0.8660254}}, drop_pose: {position: {x: 0.2, y: 0.1, z: 0.2}, orientation: {x: 0.11487646, y: -0.48662449, z: 0.19897187, w: 0.84285835}}}"

The -f option enables action feedback.

11. Hardware Connections

Arduino Uno

Component	Arduino Pin
Servo 1 Signal	D9
Servo 2 Signal	D10
Servo Power	External regulated 5V supply
Ground	Common GND

Important: Use a suitable external power supply for the servos. Do not power the servos from the Arduino 5V pin. Connect the external supply ground to Arduino GND.

Serial Configuration

Parameter	Value
Serial Port	/dev/ttyACM0
Baud Rate	115200
Communication	USB Serial
Message Format	CSV
Number of Servo Angles	2

Example message:

90,116

Each message ends with a newline character (\n).

Arduino Firmware

Firmware location:

firmware/arduino/arm_servos.ino

Upload the firmware to the Arduino Uno using Arduino IDE.

12. ROS 2 Communication

The hardware bridge subscribes to:

/arm_controller/joint_trajectory

Message type:

trajectory_msgs/msg/JointTrajectory

The Pick-and-Place server uses the following interfaces:

Interface	Purpose
/joint_states	Read current joint positions
/arm_controller/follow_joint_trajectory	Execute arm trajectories
/pick_and_place	Autonomous Pick-and-Place action

13. Troubleshooting

* If the serial port cannot be accessed, add your user to the dialout group:

sudo usermod -aG dialout $USER

Log out and log in again for the change to take effect.

* Check the Arduino serial port:

ls /dev/ttyACM*

* Ensure the Arduino and servo power supply share a common ground.
* Make sure no other application is using the Arduino serial port.
* Source the ROS 2 workspace in every terminal before running ROS 2 commands.
* Make sure only one simulation instance and one Pick-and-Place server are running.

14. Project Status

Lab 2 – Simulation and Hardware Control

* [x]	URDF robot model.
* [x]	Four revolute joints.
* [x]	Gazebo simulation.
* [x]	RViz2 visualization.
* [x]	JointTrajectory control.
* [x]	Python trajectory GUI.
* [x]	Arduino serial communication.
* [x]	Two physical servo motors.
* [x]	Integrated simulation and hardware control.

Lab 3 – Autonomous Pick-and-Place

* [x]	Custom ROS 2 Action Interface.
* [x]	Forward Kinematics implementation.
* [x]	Inverse Kinematics implementation.
* [x]	Multiple IK solutions.
* [x]	Joint limit validation.
* [x]	Quaternion orientation handling.
* [x]	Autonomous Pick-and-Place Action Server.
* [x]	Real-time distance feedback.
* [x]	Goal cancellation.
* [x]	Trajectory cancellation propagation.
* [x]	Successful Pick-and-Place test.
* [x]	Unreachable target test.
* [x]	Invalid quaternion test.
* [x]	Cancellation test.

Current Limitation: The gripper operation is a software placeholder and does not control a physical gripper actuator yet.

⸻

Developed using ROS 2 Jazzy, Gazebo, Python, and Arduino.
