#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion

class DeadReckoning(Node):
    def __init__(self, kinematics):
        super().__init__("dead_reckoning_kin")

        self.kin = kinematics

        # state = [x, y, theta]
        self.state = np.zeros(3)

        self.prev_time = None
        self.cum_dist = 0.0

        # Odometry publisher
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)

    

    def update_from_encoders(self, wheel_velocity, current_time):
        if self.prev_time is None:
            self.prev_time = current_time
            return
        
        dt = (current_time - self.prev_time).nanoseconds * 1e-9
        if dt <= 0:
            return

        # kinematics forward -> vx, vy, omega
        v = self.kin.forward(wheel_velocity)
        vx = float(v[0])
        vy = float(v[1])
        omega = float(v[2]) if len(v) > 2 else 0.0

        theta_old = float(self.state[2])

        # body → world frame
        v_x_world = vx * np.cos(theta_old) - vy * np.sin(theta_old)
        v_y_world = vx * np.sin(theta_old) + vy * np.cos(theta_old)

        # integrate pose
        dx = v_x_world * dt
        dy = v_y_world * dt

        x = float(self.state[0]) + dx
        y = float(self.state[1]) + dy
        theta = theta_old + omega * dt
        theta = (theta + np.pi) % (2*np.pi) - np.pi

        self.state = np.array([x, y, theta])
        self.cum_dist += float(np.hypot(dx, dy))
        self.prev_time = current_time

        # publish message
        self.publish_odometry(vx, vy, omega, current_time)



    def publish_odometry(self, vx, vy, omega, current_time):
        x, y, theta = self.state

        # convert yaw → quaternion
        q = Quaternion()
        q.z = float(np.sin(theta / 2.0))
        q.w = float(np.cos(theta / 2.0))

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"

        # pose
        odom.pose.pose.position.x = float(x)
        odom.pose.pose.position.y = float(y)
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q

        # twist (robot frame)
        odom.twist.twist.linear.x = float(vx)
        odom.twist.twist.linear.y = float(vy)
        odom.twist.twist.angular.z = float(omega)

        self.odom_pub.publish(odom)

    #

    def get_state(self):
        return float(self.state[0]), float(self.state[1]), float(self.state[2])

    def get_position(self):
        return float(self.state[0]), float(self.state[1])

    def get_angle(self):
        return float(self.state[2])

    def get_distance(self):
        x, y = self.state[0], self.state[1]
        return float(np.hypot(x, y))

    def get_path_length(self):
        return float(self.cum_dist)
