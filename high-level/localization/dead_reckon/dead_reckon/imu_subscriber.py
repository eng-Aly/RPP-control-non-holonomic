import math
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32

class YAWsubscriber(Node):
    def __init__(self):
        super().__init__('YAWsubscriber')
        self.yaw = 0
        self.yaw_sub = self.create_subscription(Float32, '/bno055/imu', self.yaw_callback, 10)
        self.yaw = 0
        self.yaw_actual=0
        self.diff = 0
        self.init_yaw = 0

    def init_zero(self):
        rclpy.spin_once(self, timeout_sec=0.01)
        self.init_yaw = self.diff
        self.get_logger().info("initial yaw set")
        self.get_logger().info(f"initial yaw: {self.init_yaw}")
        
    def yaw_callback(self, msg):
        self.diff = msg.data - self.init_yaw

        self.yaw = self.diff
        if self.yaw  > 180:
            self.yaw -= 360
        elif self.yaw  < -180:
            self.yaw += 360
        # self.get_logger().info(f"yaw: {self.yaw}")

    def get_yaw(self):
        return self.yaw
    
    def get_yaw_deg(self):
        return self.yaw
    
    def get_yaw_rad(self):
        return self.yaw * math.pi / 180
    
    def spin(self, timeout_sec=0.01):
        rclpy.spin_once(self, timeout_sec=timeout_sec)