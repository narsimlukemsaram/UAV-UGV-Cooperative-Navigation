import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from mavros_msgs.msg import PositionTarget
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import time

# 掩码: 仅控制速度和偏航角
# VELOCITY2D_CONTROL = 0b101111000111  # 仅VX, VY, VZ, YAW 有效
VELOCITY2D_CONTROL = 0b011111000111  # 仅VX, VY, VZ, YAW_RATE 有效

class EgoToMavros(Node):
    def __init__(self):
        super().__init__('ego_to_mavros')
        
        self.last_warn_time = time.time()  # 上一次输出的时间戳

        # 定义QoS配置，确保实时性达到100Hz
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        
        # 订阅 /ego_control_cmd 轨迹控制信息
        self.subscription = self.create_subscription(
            Odometry,
            '/ego_control_cmd',
            self.cmd_callback,
            qos_profile)
        
        # 发布 /mavros/setpoint_raw/local
        self.publisher = self.create_publisher(
            PositionTarget,
            '/mavros/setpoint_raw/local',
            10)
        
        # 创建定时器以确保100Hz的发送速率
        self.timer = self.create_timer(0.01, self.timer_callback)
        self.current_goal = PositionTarget()
        self.current_goal.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        self.current_goal.type_mask = VELOCITY2D_CONTROL

        # 标志位，判断是否接收到数据
        self.received_data = False

    def cmd_callback(self, msg: Odometry):
        # 更新标志位，表示收到数据
        self.received_data = True

        # 读取速度指令并赋值
        self.current_goal.velocity.x = msg.twist.twist.linear.x
        self.current_goal.velocity.y = msg.twist.twist.linear.y
        self.current_goal.velocity.z = msg.twist.twist.linear.z
        # self.current_goal.yaw = msg.twist.twist.angular.z
        self.current_goal.yaw_rate = msg.twist.twist.angular.z

    def timer_callback(self):
        if self.received_data:
            # 更新时间戳并发布 MAVROS 目标速度
            self.current_goal.header.stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self.current_goal)
            self.get_logger().info(f'Sent velocity: x={self.current_goal.velocity.x}, '
                                   f'y={self.current_goal.velocity.y}, z={self.current_goal.velocity.z}, yaw={self.current_goal.yaw_rate}')
            # 重置标志位，确保只发送一次
            self.received_data = False
        else:
            now = time.time()
            if now - self.last_warn_time >= 1.0:
                self.get_logger().info('No command received, not publishing to /mavros/setpoint_raw/local.')
                self.last_warn_time = now

def main(args=None):
    rclpy.init(args=args)
    node = EgoToMavros()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
