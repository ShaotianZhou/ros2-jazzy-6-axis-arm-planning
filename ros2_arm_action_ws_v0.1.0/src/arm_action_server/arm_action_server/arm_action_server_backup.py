import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from arm_action_interfaces.action import ArmControl
from sensor_msgs.msg import JointState
import time
import os
import PyKDL as kdl
from kdl_parser_py.urdf import treeFromUrdfFile
from ament_index_python.packages import get_package_share_directory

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
        
        # 机械臂配置
        self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
        self.current_joints = [0.0] * 6
        
        # 初始化运动学
        self.init_kinematics()
        
        # 发布初始状态
        self.publish_joint_states()
        self.get_logger().info('Action Server 已启动，等待目标...')

    def init_kinematics(self):
        """加载URDF并初始化KDL运动学求解器"""
        urdf_path = os.path.join(
            get_package_share_directory('arm_description'),
            'urdf', 'six_axis_arm.urdf'
        )
        
        (ok, self.tree) = treeFromUrdfFile(urdf_path)
        if not ok:
            self.get_logger().error('无法解析URDF文件')
            return False
            
        self.chain = self.tree.getChain('base_link', 'link6')
        self.num_joints = self.chain.getNrOfJoints()
        
        # 初始化求解器
        self.fk_solver = kdl.ChainFkSolverPos_recursive(self.chain)
        self.ik_solver = kdl.ChainIkSolverPos_LMA(self.chain) # Levenberg-Marquardt IK
        return True

    def publish_joint_states(self):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = self.current_joints
        self.joint_pub.publish(msg)

    def execute_callback(self, goal_handle):
        self.get_logger().info('收到目标坐标: (%.2f, %.2f, %.2f)' % 
                              (goal_handle.request.x, goal_handle.request.y, goal_handle.request.z))
        
        # 1. 设置目标位姿
        target_frame = kdl.Frame()
        target_frame.p = kdl.Vector(goal_handle.request.x, goal_handle.request.y, goal_handle.request.z)
        target_frame.M = kdl.Rotation.Identity() # 初始姿态设为水平
        
        # 2. 求解逆运动学
        q_init = kdl.JntArray(self.num_joints)
        q_out = kdl.JntArray(self.num_joints)
        
        for i in range(self.num_joints):
            q_init[i] = self.current_joints[i]
            
        ik_result = self.ik_solver.CartToJnt(q_init, target_frame, q_out)
        
        if ik_result < 0:
            self.get_logger().error('逆运动学求解失败！')
            goal_handle.abort()
            result = ArmControl.Result()
            result.success = False
            result.message = "IK Solver Failed"
            return result

        # 3. 生成轨迹并执行
        target_joints = [q_out[i] for i in range(self.num_joints)]
        steps = 100
        dt = 0.05 # 20Hz
        
        self.get_logger().info('开始运动...')
        
        for i in range(steps + 1):
            alpha = i / steps
            # 线性插值
            for j in range(6):
                self.current_joints[j] = (1 - alpha) * self.current_joints[j] + alpha * target_joints[j]
            
            self.publish_joint_states()
            
            # 发布Feedback
            feedback = ArmControl.Feedback()
            feedback.joint_positions = self.current_joints.copy()
            goal_handle.publish_feedback(feedback)
            
            time.sleep(dt)

        # 4. 返回结果
        goal_handle.succeed()
        result = ArmControl.Result()
        result.success = True
        result.message = "运动完成"
        self.get_logger().info('运动执行完毕！')
        return result

def main(args=None):
    rclpy.init(args=args)
    server = ArmActionServer()
    rclpy.spin(server)
    server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
