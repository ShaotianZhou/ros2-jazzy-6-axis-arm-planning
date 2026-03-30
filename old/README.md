# ROS2 6轴机械臂 Action 控制系统

> 🎓 机器人学作品集项目 | 基于 ROS2 Jazzy + PyKDL

## 📋 项目简介
一个完整的 ROS2 机械臂运动控制项目，实现了：
- ✅ **自定义 Action 接口** 进行位姿（位置+姿态）控制
- ✅ **纯 PyKDL 手动构建运动学链**（无 URDF 解析器依赖）
- ✅ **逆运动学求解 (IK)** + **关节空间轨迹插值**
- ✅ **RViz 实时可视化**，6 关节全联动
- ✅ **无节点冲突**，运动后永久保持位姿

## 🛠️ 技术栈
- **ROS2**: Jazzy Jalisco
- **通信机制**: Action (ament_cmake 自定义接口)
- **运动学**: PyKDL (Levenberg-Marquardt IK 算法)
- **可视化**: RViz2 + robot_state_publisher
- **开发语言**: Python 3.12

## 🚀 快速开始
- **一定要确保确保每一个bash窗口都调用了underlay**
	调用方法：`source /opt/ros/jazzy/setup.bash`

### 1. 环境依赖
- ROS2 Jazzy

### 2. 构建项目
在工作空间内
	
	
	
	colcon build --symlink-install

### 3. 新建bash启动Rviz

	source install/setup.bash
	ros2 launch arm_description display.launch.py
	
### 4. 新建bash启动Server并配置Rviz
`Server`启动后`Rviz`才会接收到 `joint_states`信息，并获取`tf`数据用于计算`robot_states`
#### 在工作空间内

	source install/setup.bash
	ros2 run arm_action_server arm_action_server
#### 在Rviz内
`Fixed_frame`选择`base_link`
点击`Add`添加`RobotModel`，`RobotModel`添加后，在下拉菜单内，将`Description Topic`选择为`robot_description`
完成选择后，应可以看到一六轴机械臂模型
### 5. 新建bash启动client并发送请求
#### 在工作空间内

	source install/setup.bash
	ros2 run arm_action_client arm_action_client <x> <y> <z> <roll> <pitch> <yaw>
示例：

	ros2 run arm_action_client arm_action_client 0.4 0.4 0.7 0.2 0.3 0.2
运行后，如果指定坐标机械臂可以到达，逆解器会生成路径驱动机械臂到以指定位姿(roll pitch yaw)达指定位置(x y z)
