import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from arm_action_interfaces.action import ArmControl
from sensor_msgs.msg import JointState
import time
import PyKDL as kdl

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
        
        
        
        # 关节状态发布者
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)
        
        # 机械臂配置（与URDF完全一致）
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        self.current_joints = [0.0] * 6
        
        # 初始化运动学（纯PyKDL，无任何解析器）
        self.init_kinematics()
        
        # 发布初始状态
        self.timer = self.create_timer(1.0, self.publish_joint_init)  # 延迟1秒发布初始化消息
        self.get_logger().info('✅ Action Server 启动，等待1秒后初始化机械臂...')

    def publish_joint_init(self):
        """
                【修复后】初始化函数：延迟发布 + 多次发送，确保robot_state_publisher接收
        作用：强制生成TF坐标，RViz显示所有link
        """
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
        # ======================
        # joint1: 旋转轴Z | 偏移 0 0 0.1
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotZ),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.1))
            )
        )
        # joint2: 旋转轴Y | 偏移 0 0 0.3
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotY),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.3))
            )
        )
        # joint3: 旋转轴Y | 偏移 0 0 0.3
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotY),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.3))
            )
        )
        # joint4: 旋转轴Z | 偏移 0 0 0.25
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotZ),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.25))
            )
        )
        # joint5: 旋转轴Y | 偏移 0 0 0.2
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotY),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.2))
            )
        )
        # joint6: 旋转轴Z | 偏移 0 0 0.15
        self.chain.addSegment(
            kdl.Segment(
                kdl.Joint(kdl.Joint.RotZ),
                kdl.Frame(kdl.Vector(0.0, 0.0, 0.15))
            )
        )

        # 初始化运动学求解器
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

    def execute_callback(self, goal_handle):
        """Action执行主逻辑"""
        x = goal_handle.request.x
        y = goal_handle.request.y
        z = goal_handle.request.z
        roll = goal_handle.request.roll
        pitch = goal_handle.request.pitch
        yaw = goal_handle.request.yaw
        self.get_logger().info(f'📥 目标位姿: X={x:.2f}, Y={y:.2f}, Z={z:.2f} | R={roll:.2f}, P={pitch:.2f}, Y={yaw:.2f}')

        # 目标位姿
        target_pose = kdl.Frame()
        target_pose.p = kdl.Vector(x, y, z)
        target_pose.M = kdl.Rotation.RPY(roll, pitch, yaw)

        # 逆解初始化
        q_init = kdl.JntArray(self.num_joints)
        q_out = kdl.JntArray(self.num_joints)
        for i in range(self.num_joints):
            q_init[i] = self.current_joints[i]

        # 逆运动学求解
        if self.ik_solver.CartToJnt(q_init, target_pose, q_out) < 0:
            self.get_logger().error('❌ 逆运动学求解失败')
            goal_handle.abort()
            return ArmControl.Result(success=False, message="IK求解失败")

        # 平滑轨迹插值
        target_joints = [q_out[i] for i in range(6)]
        steps, dt = 100, 0.05
        self.get_logger().info('🚀 开始执行运动')

        for i in range(steps + 1):
            alpha = i / steps
            # 线性插值
            for j in range(6):
                self.current_joints[j] = (1-alpha)*self.current_joints[j] + alpha*target_joints[j]
            
            self.publish_joint_states()
            # 发布反馈
            feedback = ArmControl.Feedback()
            feedback.joint_positions = self.current_joints.copy()
            goal_handle.publish_feedback(feedback)
            time.sleep(dt)

        # 完成任务
        goal_handle.succeed()
        self.get_logger().info('✅ 运动执行完成！')
        return ArmControl.Result(success=True, message="运动完成")

def main(args=None):
    rclpy.init(args=args)
    server = ArmActionServer()
    rclpy.spin(server)
    server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
