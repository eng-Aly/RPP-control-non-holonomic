#!/usr/bin/env python3

import numpy as np
from rclpy.time import Time
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from  std_msgs.msg import Float32MultiArray

from .IMU_class import IMU_handler
from .imu_subscriber import YAWsubscriber
from .DeadReckoning import DeadReckoning
from robot_kinematics_pkg.diff_kin import DiffDriveKinematics


class odomnode(Node):
    def __init__(self):
        super().__init__("dead_reckoning_node")
        self.get_logger().info("odom start")
        # Create classes
        self.imu = IMU_handler()
        #change params to ugv robot 
        self.kin = DiffDriveKinematics(0.90, 0.75, 0.075)
        self.dr = DeadReckoning(self.kin, self.imu)

        self.last_wheel_vel = np.zeros(4)  # Wheel velocities array

        self.sub_vel = self.create_subscription( Float32MultiArray, "/encoder_speed", self.encoder_callback, 10) # subscriber

        self.imu_sub = self.create_subscription( Imu, "/bno055/imu", self.imu.imu_callback, 10) # IMU subscriber

        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)  # Odometry publisher



    def encoder_callback(self, msg): # Receive wheel velocities
        fl =msg.data[0]
        fr= msg.data[1]
        rl= msg.data[2]
        rr= msg.data[3]
        wheel_vel = [fl , fr , rl ,rr]
        now = self.get_clock().now()
        self.dr.update_from_encoders(wheel_vel , now)
        # self.get_logger().info("PUBLISHING TO ODOM NOW")
        self.publish_odom()

    def publish_odom(self):
        # Get DR pose
        x, y , theta = self.dr.get_state()
        

        #  Odometry message
        odom = Odometry()
        now = self.get_clock().now()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y

        # Convert yaw to quaternion
        odom.pose.pose.orientation.z = np.sin(theta / 2.0)
        odom.pose.pose.orientation.w = np.cos(theta / 2.0)
        
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init()
    node = odomnode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

