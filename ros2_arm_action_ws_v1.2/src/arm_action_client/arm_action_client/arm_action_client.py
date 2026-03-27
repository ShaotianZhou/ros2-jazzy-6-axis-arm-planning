import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from arm_action_interfaces.action import ArmControl
import sys

class ArmActionClient(Node):
    def __init__(self):
        super().__init__('arm_action_client')
        self._action_client = ActionClient(self, ArmControl, 'arm_control')

    def send_goal(self, x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
        goal_msg = ArmControl.Goal()
        goal_msg.x = x
        goal_msg.y = y
        goal_msg.z = z
        goal_msg.roll = roll
        goal_msg.pitch = pitch
        goal_msg.yaw = yaw

        self.get_logger().info('等待Server连接...')
        self._action_client.wait_for_server()
        
        self.get_logger().info(f'发送目标位姿: X={x:.2f}, Y={y:.2f}, Z={z:.2f} | R={roll:.2f}, P={pitch:.2f}, Y={yaw:.2f}')
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg, feedback_callback=self.feedback_callback)
        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('目标被拒绝！')
            rclpy.shutdown()
            return

        self.get_logger().info('目标已被接受，执行中...')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.get_logger().info('结果: %s - %s' % (result.success, result.message))
        rclpy.shutdown()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        # 仅打印，不刷屏
        pass 

def main(args=None):
    rclpy.init(args=args)
    client = ArmActionClient()
    
    # 默认目标点，或者从命令行读取
    if len(sys.argv) >= 4:
        x = float(sys.argv[1])
        y = float(sys.argv[2])
        z = float(sys.argv[3])
        roll = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
        pitch = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
        yaw = float(sys.argv[6]) if len(sys.argv) > 6 else 0.0
    else:
        # 默认测试位姿（保证6关节全动）
        x, y, z = 0.3, 0.2, 0.8
        roll, pitch, yaw = 0.5, 0.3, 1.0  # 给非零姿态，强制后3关节动
        print("使用默认测试位姿（保证6关节全动）")
        
    client.send_goal(x, y, z, roll, pitch, yaw)

    rclpy.spin(client)

if __name__ == '__main__':
    main()
