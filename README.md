#📌 Project Introduction
This project is a **6-axis robotic arm control system developed based on ROS 2 Jazzy**.
Currently completed core functions: forward/inverse kinematics solving, **RRT* optimal path planning,** PyBullet collision detection & obstacle avoidance, fifth-order polynomial trajectory smoothing, and ROS2 Action client-server communication architecture.

Simulation is implemented with **RViz visualization + PyBullet physics collision check**.

Video contains a regular repository usage with 2 successful motion plan and a failed one with error report

Note: Gazebo physical simulation integration is still under development and not included in the current v1.0.0 version.

#✅ Completed Core Features
* Standard 6-DOF robotic arm URdf modeling & RViz visualization
* Forward & Inverse Kinematics (IK) solver for end-effector pose
* RRT* path planning algorithm for automatic obstacle avoidance
* PyBullet real-time collision detection for the entire manipulator
* 250-point smooth trajectory generation with fifth-order polynomial interpolation
* ROS2 Action communication framework (Server + Client)
* 80% RRT* Motion Plan Success Rate with less than 2ms planning time
* Custom action interface for target pose control (XYZ + RPY)

#💻 Environment Configuration
| Software            | Version |
| :------------       |:---------------|
| OS                  | Ubuntu 24.04(Noble) |
| ROS2                | Jazzy Jalisco |
| Physics Engine      | PyBullet |
| Visualization       | RViz2 |
| Programming Language| Python 3.12 |

# Package Structure
The workspace contains four independent functional packages with clear responsibilities:
ros2_arm_action_ws/
├── arm_description         # Robot URDF model + RViz launch files
├── arm_action_interfaces   # Custom Action message definition
├── arm_action_server       # Core algorithm node: IK + RRT* + collision + trajectory
└── arm_action_client       # Send target XYZ/RPY pose to control the arm
##Package Description
* arm_description
Store 6-axis arm URDF file, complete inertial & collision parameters, RViz display launch script.
* arm_action_interfaces
Custom action definition: receive end-effector (x,y,z,roll,pitch,yaw) goal, return execution status.
* arm_action_server
Core logic integration: IK inverse solving → RRT* obstacle-free path search → collision check → generate 250 smooth trajectory points.
* arm_action_client
Simple client node, manually publish target pose to trigger arm automatic movement.

#🔧 Installation & Build
**1. Install Dependencies**

* bash
```
sudo apt update
sudo apt install ros-jazzy-ros-base ros-jazzy-rviz2 -y
pip3 install pybullet --break-system-packages
```

**2. Compile Workspace**

* bash
```
cd ~/ros2_arm_action_ws
colcon build --symlink-install
source install/setup.bash
```
#🚀 How to Run (Current Available Version)
* Launch RViz visualization
	`ros2 launch arm_description display.launch.py`
	 1. Add "Robot Model" and select "/robot_description" as topic
	 2. In "Fixed Frame", select "base_link" as "Fixed Frame"
	 3. After `ros2 run arm_action_server arm_action_server`. Add "Marker" and select what's in the topic to show it on screen
* Start Action Server
	`ros2 run arm_action_server arm_action_server`
* Start Client & send target pose
	`ros2 run arm_action_client arm_action_client`

Workflow automatically executed:

Target Pose Input → IK Solve Joint Angles → RRT* Obstacle-free Path Planning → PyBullet Collision Check → Generate 250 Smooth Trajectory Points → RViz Play Motion

#🧠 Core Algorithm Principle
* **Inverse Kinematics**
Calculate all joint angles from end-effector Cartesian position and attitude.
* **RRT* Path Planning**
Optimal rapidly-exploring random tree algorithm, search safe & shortest joint space path avoiding obstacles.
* **PyBullet Collision Detection**
Load URDF in PyBullet, detect collision between links and obstacles in real time during path generation.
* **Trajectory Smoothing**
Use fifth-order polynomial interpolation to generate 250 trajectory points, control motion interval 0.01s to ensure smooth and stable movement.

#📋 Version Info
* Current Version: **v1.0.0**
* Content: Complete IK + RRT* + obstacle avoidance + smooth trajectory + RViz visualization
* To be updated: Gazebo Harmonic physical simulation integration (next iteration)

#⚠️ Notes
* All joint limits are preset in URDF; do not send unreachable target poses.
* PyBullet collision warnings are normal during node startup; no impact on operation.
* Always source the workspace after compilation: source install/setup.bash
* Gazebo function is temporarily reserved for subsequent updates, not available in this version.
* RRT* Motion Plan Algorithm is evaluated by a 100 sample random obstacle position test, with result as 80% success rate and less than 2ms motion plan time


#📄 License
Open source under **MIT License**, free for learning and secondary development.

