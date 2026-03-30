from scipy.interpolate import interp1d, make_interp_spline
import matplotlib.pyplot as plt
import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from arm_action_interfaces.action import ArmControl
from sensor_msgs.msg import JointState
import time
import PyKDL as kdl
import pybullet as p
import pybullet_data
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
import random
import math
import numpy as np

# ===================== 新增：障碍物全局参数 =====================
# 障碍物尺寸（边长0.3米）
OBSTACLE_SIZE = 0.3
# 障碍物在世界坐标系的位置（可自行修改）
OBSTACLE_POS = [0.5, 0.0, 0.15]
OBSTACLE_ORI = [0.0, 0.0, 0.0, 1.0]  # 无旋转
# ==============================================================

class RRTStar:
    def __init__(self, start, goal, collision_checker,
                 max_iter=1000, step_size=0.1, goal_bias=0.1,
                 search_radius=0.2, joint_limits=None):
        """
        RRT* 初始化
        start: 起点关节角 [θ1,θ2,θ3,θ4,θ5,θ6]
        goal: 目标关节角 [θ1,θ2,θ3,θ4,θ5,θ6]
        collision_checker: 碰撞检测函数
        max_iter: 最大迭代次数
        step_size: 每步延伸的步长（弧度）
        goal_bias: 目标偏向概率（0-1）
        search_radius: RRT* 重连搜索半径
        joint_limits: 关节限位 [[min,max], [min,max], ...]
        """
        self.start = np.array(start)
        self.goal = np.array(goal)
        self.collision_check = collision_checker
        self.max_iter = max_iter
        self.step_size = step_size
        self.goal_bias = goal_bias
        self.search_radius = search_radius

        # 默认关节限位（-π 到 π，可根据你的URDF修改）
        if joint_limits is None:
            self.joint_limits = [(-math.pi, math.pi)] * 6
        else:
            self.joint_limits = joint_limits

        # 树结构：节点列表 + 父节点索引
        self.nodes = [self.start]
        self.parents = [-1]
        self.costs = [0.0]

    def distance(self, q1, q2):
        """计算两个C空间点的欧氏距离"""
        return np.linalg.norm(q1 - q2)

    def sample(self):
        """采样：带目标偏向"""
        if random.random() < self.goal_bias:
            return self.goal  # 目标偏向
        else:
            # 随机采样（在关节限位内）
            q_rand = []
            for (min_q, max_q) in self.joint_limits:
                q_rand.append(random.uniform(min_q, max_q))
            return np.array(q_rand)

    def nearest(self, q_rand):
        """找树上离 q_rand 最近的节点"""
        min_dist = float('inf')
        nearest_idx = 0
        for i, node in enumerate(self.nodes):
            dist = self.distance(node, q_rand)
            if dist < min_dist:
                min_dist = dist
                nearest_idx = i
        return nearest_idx

    def steer(self, q_near, q_rand):
        """从 q_near 向 q_rand 小步延伸，得到 q_new"""
        direction = q_rand - q_near
        dist = self.distance(q_near, q_rand)
        if dist < self.step_size:
            return q_rand
        else:
            return q_near + (direction / dist) * self.step_size

    def is_edge_collision_free(self, q1, q2, num_checks=10):
        """检查 q1 到 q2 的路径是否碰撞（线性插值检查）"""
        for i in range(num_checks + 1):
            alpha = i / num_checks
            q_check = (1 - alpha) * q1 + alpha * q2
            if self.collision_check(q_check.tolist()):
                return False
        return True

    def find_near_nodes(self, q_new):
        """RRT* 特有：找 q_new 附近的所有节点（用于重连优化）"""
        near_indices = []
        for i, node in enumerate(self.nodes):
            if self.distance(node, q_new) < self.search_radius:
                near_indices.append(i)
        return near_indices

    def plan(self):
        """RRT* 主规划函数"""
        for i in range(self.max_iter):
            # 1. 采样
            q_rand = self.sample()

            # 2. 找最近节点
            nearest_idx = self.nearest(q_rand)
            q_near = self.nodes[nearest_idx]

            # 3. 小步延伸
            q_new = self.steer(q_near, q_rand)

            # 4. 检查 q_new 和路径是否安全
            if not self.collision_check(q_new.tolist()) and \
                    self.is_edge_collision_free(q_near, q_new):
                

                # 5. RRT* 优化：找附近节点，选择最优父节点
                near_indices = self.find_near_nodes(q_new)
                best_parent_idx = nearest_idx
                best_cost = self.costs[nearest_idx] + self.distance(q_near, q_new)

                for idx in near_indices:
                    node = self.nodes[idx]
                    cost = self.costs[idx] + self.distance(node, q_new)
                    if cost < best_cost and self.is_edge_collision_free(node, q_new):
                        best_parent_idx = idx
                        best_cost = cost

                # 6. 加入新节点
                self.nodes.append(q_new)
                self.parents.append(best_parent_idx)
                self.costs.append(best_cost)

                # 7. RRT* 优化：重连附近节点
                for idx in near_indices:
                    node = self.nodes[idx]
                    new_cost = best_cost + self.distance(q_new, node)
                    if new_cost < self.costs[idx] and self.is_edge_collision_free(q_new, node):
                        self.parents[idx] = len(self.nodes) - 1
                        self.costs[idx] = new_cost

                # 8. 检查是否到达目标
                if self.distance(q_new, self.goal) < self.step_size:
                    if self.is_edge_collision_free(q_new, self.goal):
                        self.nodes.append(self.goal)
                        self.parents.append(len(self.nodes) - 2)
                        self.costs.append(self.costs[-1] + self.distance(q_new, self.goal))
                        return self.extract_path()
            else:
                print(f"下一点存在碰撞，当前迭代次数为{i}")
        # 迭代完没找到
        print("⚠️ RRT* 未找到路径，尝试增加迭代次数")
        return None

    def extract_path(self):
        """从目标回溯到起点，提取路径"""
        path = []
        idx = len(self.nodes) - 1
        while idx != -1:
            path.append(self.nodes[idx].tolist())
            idx = self.parents[idx]
        path.reverse()  # 反转成起点到目标
        return path


class ArmActionServer(Node):
    def __init__(self):
        super().__init__('arm_action_server')
        
        # 初始化Action Server
        self._action_server = ActionServer(
            self,
            ArmControl,
            'arm_control',
            self.execute_callback
        )

        # 新增：初始化障碍物
        self.init_collision_checker()
        self.init_obstacle()

        # RViz Marker发布器
        self.marker_pub = self.create_publisher(Marker, 'obstacle_marker', 10)

        # 关节状态发布者
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)

        # 机械臂配置（与URDF完全一致）
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        self.current_joints = [0.0] * 6
        self.num_joints = 6
        # 初始化碰撞检测引擎
        self.init_collision_checker()
        # 初始化运动学（纯PyKDL，无任何解析器）
        self.init_kinematics()
        
        # 发布初始状态
        self.timer = self.create_timer(1.0, self.publish_joint_init)  # 延迟1秒发布初始化消息
        # 定时发布Marker（保证RViz一直显示）
        self.marker_timer = self.create_timer(0.1, self.publish_obstacle_marker)
        self.get_logger().info('✅ Action 服务已启动 | RRT* 路径规划已启用')

    # ===================== 新增：初始化障碍物（PyBullet碰撞体） =====================
    def init_obstacle(self):
        # 1. 创建正方体碰撞形状
        self.obstacle_col = p.createCollisionShape(
            p.GEOM_BOX,
            halfExtents=[OBSTACLE_SIZE / 2, OBSTACLE_SIZE / 2, OBSTACLE_SIZE / 2]
        )
        # 2. 创建障碍物实体（加入PyBullet物理世界）
        self.obstacle_id = p.createMultiBody(
            baseMass=0,  # 质量0=固定不动
            baseCollisionShapeIndex=self.obstacle_col,
            basePosition=OBSTACLE_POS,
            baseOrientation=OBSTACLE_ORI
        )
        self.get_logger().info(f"✅ 障碍物加载完成：边长{OBSTACLE_SIZE}m，位置{OBSTACLE_POS}")

    # ===================== 新增：发布RViz可视化障碍物 =====================
    def publish_obstacle_marker(self):
        marker = Marker()
        marker.header.frame_id = "base_link"  # 必须和机械臂基座一致
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        # 位置尺寸（和PyBullet完全同步）
        marker.pose.position.x = OBSTACLE_POS[0]
        marker.pose.position.y = OBSTACLE_POS[1]
        marker.pose.position.z = OBSTACLE_POS[2]
        marker.scale.x = OBSTACLE_SIZE
        marker.scale.y = OBSTACLE_SIZE
        marker.scale.z = OBSTACLE_SIZE
        # 颜色（红色半透明，方便看）
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 0.7
        # 发布
        self.marker_pub.publish(marker)

    def init_collision_checker(self):
        """初始化碰撞检测，打印全链路信息，确认索引对应关系"""
        self.pc = p.connect(p.DIRECT)
        p.setAdditionalSearchPath(pybullet_data.getDataPath())
        p.setGravity(0, 0, -9.81)

        # ⚠️ 必须改成你自己的URDF绝对路径！
        urdf_path = "/home/zhousht/ros2_arm_action_ws/src/arm_description/urdf/six_axis_arm.urdf"
        self.robot_id = p.loadURDF(urdf_path, useFixedBase=True)

        # 🔥 关键1：打印完整的link索引对应关系，彻底确认索引
        self.num_pybullet_joints = p.getNumJoints(self.robot_id)
        self.get_logger().info("=" * 60)
        self.get_logger().info(f"PyBullet 加载完成，总关节数：{self.num_pybullet_joints}")
        self.link_name_map = {}  # 存link名→索引，方便调试
        self.link_parent_map = {}  # 存link索引→父索引
        for i in range(self.num_pybullet_joints):
            info = p.getJointInfo(self.robot_id, i)
            joint_name = info[1].decode('utf-8')
            link_name = info[12].decode('utf-8')
            parent_link_idx = info[16]
            self.link_name_map[link_name] = i
            self.link_parent_map[i] = parent_link_idx
            self.get_logger().info(
                f"索引{i} | 关节：{joint_name} | Link：{link_name} | 父Link索引：{parent_link_idx}"
            )
        self.get_logger().info("=" * 60)

    def check_self_collision(self, joint_angles):
        """
        穿透必触发的碰撞检测
        joint_angles：当前关节角列表，顺序必须是[joint1, joint2, joint3, joint4, joint5, joint6]
        """
        # 🔥 关键2：打印当前检测的关节角，确认PyBullet姿态和RViz完全一致
        # self.get_logger().info(f"当前检测的关节角：{[round(x, 2) for x in joint_angles]}")

        # 1. 严格按索引设置关节角，确保PyBullet里的姿态和RViz完全一致
        for i in range(min(self.num_joints, self.num_pybullet_joints)):
            p.resetJointState(self.robot_id, i, joint_angles[i])

        # 2. 强制PyBullet更新碰撞状态，必须加！
        p.performCollisionDetection()

        # 3. 遍历所有非相邻link对，一个不漏
        for i in range(self.num_pybullet_joints):
            for j in range(i + 1, self.num_pybullet_joints):
                # 排除直接相连的父子link
                info_i = p.getJointInfo(self.robot_id, i)
                info_j = p.getJointInfo(self.robot_id, j)
                parent_of_j = info_j[16]
                parent_of_i = info_i[16]
                is_connected = (parent_of_j == i) or (parent_of_i == j)

                if is_connected:
                    continue

                # 计算最小距离
                closest = p.getClosestPoints(self.robot_id, self.robot_id, 0.1, linkIndexA=i, linkIndexB=j)
                if closest:
                    dist = closest[0][8]
                    # sprint(f"Link{i} 与 Link{j} 距离：{dist:.4f}m")

                    # ✅ 关键判定：距离 ≤ 0 → 判定为接触/碰撞
                    if dist <= 0.015:
                        self.get_logger().info(f"⚠️⚠️ 【碰撞触发】Link{i} 与 Link{j} 发生接触/穿透！距离={dist:.4f}")
                        print(f"⚠️⚠️ 【碰撞触发】Link{i} 与 Link{j} 发生接触/穿透！距离={dist:.4f}")
                        collision_found = True
                        return True

        # 无碰撞
        return False

    def check_external_collision(self, joint_angles):
        """
        检测机械臂是否撞到障碍物
        返回：True=碰撞，False=安全
        """
        # 1. 设置机械臂当前姿态（和自检测一致）
        for i in range(min(self.num_joints, self.num_pybullet_joints)):
            p.resetJointState(self.robot_id, i, joint_angles[i])

        # 2. 强制更新碰撞状态
        p.performCollisionDetection()

        # 3. 遍历机械臂所有连杆，检测与障碍物的距离
        for link_id in range(self.num_pybullet_joints):
            closest_points = p.getClosestPoints(
                bodyA=self.robot_id,  # 机械臂
                bodyB=self.obstacle_id,  # 障碍物
                linkIndexA=link_id,  # 当前机械臂连杆
                linkIndexB=-1,  # 障碍物是整体，固定-1
                distance=0.5  # 检测范围0.5米
            )

            if closest_points:
                dist = closest_points[0][8]
                # ✅ 你的判定规则：距离 ≤ 0 = 碰撞
                if dist <= 0.015:
                    self.get_logger().info(
                        f"⚠️ 撞障碍物！连杆{link_id} 距离={dist:.4f}m"
                    )
                    return True

        return False

    def check_collision(self, joint_angles):
        """
        总碰撞检测：
        1. 自碰撞（连杆互穿）
        2. 外部碰撞（撞障碍物）
        返回：True=碰撞，False=安全
        """
        # 先检测自碰撞（你原来的函数）
        if self.check_self_collision(joint_angles):
            return True
        # 再检测障碍物碰撞
        if self.check_external_collision(joint_angles):
            return True
        # 都安全
        return False

    def publish_joint_init(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [0.0]*6  # 全零初始化
        
        # 连续发3次，防止丢失
        for _ in range(3):
            self.joint_pub.publish(msg)
            time.sleep(0.1)
        
        self.get_logger().info('📌 机械臂初始化完成！TF已生成，RViz可选择base_link')
        # 销毁定时器，只执行一次初始化
        self.timer.cancel()

    def init_kinematics(self):
        """
        严格按照PyKDL API构建运动学链
        100%匹配URDF关节类型/偏移量，无语法/参数错误
        """
        self.chain = kdl.Chain()
        self.num_joints = 6
        # ======================
        # 逐关节构建（对应URDF）
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotZ), kdl.Frame(kdl.Vector(0, 0, 0.1))))
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotY), kdl.Frame(kdl.Vector(0, 0, 0.3))))
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotY), kdl.Frame(kdl.Vector(0, 0, 0.3))))
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotZ), kdl.Frame(kdl.Vector(0, 0, 0.25))))
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotY), kdl.Frame(kdl.Vector(0, 0, 0.2))))
        self.chain.addSegment(kdl.Segment(kdl.Joint(kdl.Joint.RotZ), kdl.Frame(kdl.Vector(0, 0, 0.15))))
        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)
        self.ik_solver = kdl.ChainIkSolverPos_LMA(self.chain)
        self.get_logger().info('✅ 运动学链构建完成')

    def publish_joint_states(self):
        """发布关节状态"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.current_joints
        self.joint_pub.publish(msg)

    def generate_smooth_quintic_path(self, original_path, smooth_point_num):
        original_path_np = np.array(original_path)
        key_point_num, joint_num = original_path_np.shape
        poly_order = min(5, key_point_num - 1)
        original_time = np.linspace(0, 1, key_point_num)
        smooth_time = np.linspace(0, 1, smooth_point_num)
        smooth_path = np.zeros((smooth_point_num, joint_num))
        for joint_idx in range(joint_num):
            quintic_interp = make_interp_spline(
                original_time,
                original_path_np[:, joint_idx],
                k=poly_order,
                # bc_type=('clamped', 'clamped')
            )
            smooth_path[:, joint_idx] = quintic_interp(smooth_time)

        return smooth_path


    def execute_callback(self, goal_handle):
        # 1. 获取目标位姿 + 记录初始状态
        x, y, z = goal_handle.request.x, goal_handle.request.y, goal_handle.request.z
        roll, pitch, yaw = goal_handle.request.roll, goal_handle.request.pitch, goal_handle.request.yaw
        initial_joints = self.current_joints.copy()
        self.get_logger().info(f'📥 目标位姿: X={x:.2f}, Y={y:.2f}, Z={z:.2f} | R={roll:.2f}, P={pitch:.2f}, Y={yaw:.2f}')

        # 2. IK 求解目标关节角
        target_pose = kdl.Frame(kdl.Rotation.RPY(roll,pitch,yaw), kdl.Vector(x,y,z))
        q_init = kdl.JntArray(self.num_joints)
        q_out = kdl.JntArray(self.num_joints)
        for i in range(6): q_init[i] = self.current_joints[i]

        if self.ik_solver.CartToJnt(q_init, target_pose, q_out) < 0:
            self.get_logger().error('❌ IK求解失败')
            goal_handle.abort()
            return ArmControl.Result(success=False, message="IK求解失败")

        target_joints = [q_out[i] for i in range(6)]
        dt = 0.02

        # 3. ⭐⭐ RRT* 路径规划（核心！）
        # ==============================================
        self.get_logger().info('🔍 启动 RRT* 路径规划...')
        rrt_star = RRTStar(
            start=initial_joints,
            goal=target_joints,
            collision_checker=self.check_collision,
            max_iter=3000,  # 迭代次数，越多越容易找到
            step_size=0.1,  # 步长（弧度）
            goal_bias=0.15,  # 目标偏向概率
            search_radius=0.5  # RRT* 优化搜索半径
        )

        rrt_path = rrt_star.plan()

        if rrt_path is None:
            self.get_logger().error('❌ RRT* 未找到无碰撞路径')
            goal_handle.abort()
            return ArmControl.Result(success=False, message="RRT* 未找到路径")

        self.get_logger().info(f'✅ RRT* 找到路径！共 {len(rrt_path)} 个点')
        # smooth_path = self.generate_smooth_quintic_path(rrt_path, 250)

        # 4. 路径平滑插值（让运动更流畅）
        # ==============================================
        """
        smooth_path = []
        for i in range(len(rrt_path) - 1):
            q1 = np.array(rrt_path[i])
            q2 = np.array(rrt_path[i+1])
            num_interp = 20  # 每两个RRT*点之间插20步
            for j in range(num_interp):
                alpha = j / num_interp
                q_interp = (1-alpha)*q1 + alpha*q2
                smooth_path.append(q_interp.tolist())
        smooth_path.append(rrt_path[-1])
        """
        smooth_path = self.generate_smooth_quintic_path(rrt_path, 300)
        # 5. 执行运动 + 🔥 实时碰撞检测（第二层防护）
        # ==============================================
        self.get_logger().info('🚀 开始运动（实时碰撞检测已开启）')
        for point in smooth_path:
            # 🔥 核心：每一步都检查碰撞
            if self.check_collision(point):
                self.get_logger().error('⚠️ 运动中检测到碰撞！立即停止！')
                goal_handle.abort()
                return ArmControl.Result(success=False, message="运动中检测到碰撞，已停止")
            # 无碰撞，继续运动
            self.current_joints = point
            self.publish_joint_states()
            feedback = ArmControl.Feedback()
            feedback.joint_positions = self.current_joints.copy()
            goal_handle.publish_feedback(feedback)
            time.sleep(dt)

        # 运动完成
        goal_handle.succeed()
        self.get_logger().info('🎉 运动完成！RRT* 路径规划成功')
        return ArmControl.Result(success=True, message="RRT* 路径规划运动完成")


def main(args=None):
    rclpy.init(args=args)
    server = ArmActionServer()
    rclpy.spin(server)
    server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
