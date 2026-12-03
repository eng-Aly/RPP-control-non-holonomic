#!/usr/bin/env python3
import numpy as np
import rclpy
from rclpy.time import Time
from robot_kinematics_pkg.mecanum_kin import MecanumKinematics 
from .IMU_class import IMU_handler 
from rclpy.node import Node



class DeadReckoning(Node):
    def __init__(self, kinematics, imu_handler,imu_flag=True):
        super().__init__("dead_reckoning_enc")
        self.kin = kinematics
        self.imu = imu_handler
        self.imu_flag=imu_flag
        self.state = np.zeros(3)  # x, y, theta
        self.prev_time = None
        self.theta = 0
        # imu handler now provides a zeroed yaw via get_yaw_zeroed()
        self.imu_yaw_offset = None  # kept for backward compatibility (unused)
        self.robot_width=0.75
        self.logger_timer=self.create_timer(3,self.logger_timer_callback)

    def update_from_encoders(self, wheel_velocity, current_time):

        if self.prev_time is None:
            self.prev_time = current_time
            return

        dt = (current_time - self.prev_time).nanoseconds * 1e-9
        if dt <= 0:
            return

        v = self.kin.forward(wheel_velocity)
        vx = v[0]
        vy = v[1]
        theta_old = float(self.state[2])

        # rotate body-frame velocities into world frame using previous heading
        v_x_world = vx * np.cos(theta_old) - vy * np.sin(theta_old)
        v_y_world = vx * np.sin(theta_old) + vy * np.cos(theta_old)

        x = float(self.state[0]) + v_x_world * dt
        y = float(self.state[1]) + v_y_world * dt



        # use zeroed yaw from IMU handler so startup orientation maps to 0.0
        if self.imu_flag:
            # try:
            #     imu_yaw = float(self.imu.get_yaw_zeroed())
            # except Exception:
                # fallback if IMU handler doesn't have the helper
            imu_yaw = float(self.imu.get_yaw())
                # if self.imu_yaw_offset is None:
                #     self.imu_yaw_offset = imu_yaw
                # imu_yaw = imu_yaw - self.imu_yaw_offset
            self.theta = imu_yaw
        else:
            v_l = (wheel_velocity[0]+wheel_velocity[2])/2
            v_r = (wheel_velocity[1]+wheel_velocity[3])/2
            ds_l = v_l * dt
            ds_r = v_r * dt
            dtheta = (ds_r - ds_l) / self.robot_width
            self.theta +=dtheta 

        # normalize angle to [-pi, pi]
        self.theta = (self.theta + np.pi) % (2 * np.pi) - np.pi

        self.state = np.array([x, y, self.theta])
        self.prev_time = current_time
 

    def get_position(self):
        return float(self.state[0]), float(self.state[1])

    def get_state(self):
        return float(self.state[0]), float(self.state[1]), float(self.state[2])

    def get_angle(self): 
        return float(self.state[2])
    def logger_timer_callback(self):
        self.get_logger().info(f"{self.state}")
        
        

