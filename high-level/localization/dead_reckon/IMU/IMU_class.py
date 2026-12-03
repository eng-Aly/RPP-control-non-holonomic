#!/usr/bin/env python3
import numpy as np
from geometry_msgs.msg import Quaternion
import rclpy
from rclpy.time import Time

class IMU_handler:
    def __init__(self):
        self.orientation = np.zeros((3,1))  #(row, bitch, yaw)
        self.angular_velocity = np.zeros((3,1))  #(wx,wy,wz)
        self.linear_acceleration = np.zeros((3,1)) 
        self.velocity = np.zeros((3,1)) #(Vx ,Vy,Vz)
        self.position = np.zeros((3,1))
        self.prev_time = self.get_clock().now()

    def update_from_IMU(self,ims_msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.prev_time ).to_sec()
        if dt <= 0:
            return
        self.prev_time = current_time
        self.angular_velocity = np.array[
            [ims_msg.angular_velocity.x],
            [ims_msg.angular_velocity.y],
            [ims_msg.angular_velocity.x]
        ]
        self.linear_acceleration = np.array[
            [ims_msg.linear_acceleration.x],
            [ims_msg.linear_acceleration.y],
            [ims_msg.linear_acceleration.z]
        ]
        
        self.velocity += self.linear_acceleration *dt
        self.orientation += self.angular_velocity * dt
        self.position += self.velocity * dt
    #getters 
    def get_accel(self):
        return self.linrear_acceleration.flatten().tolist()
    def get_yaw(self):
        return float(self.orientation[2,0])
    def get_velocity(self):
        return self.velocity.flotten().tolist()
    
    #setters
    def set_postion(self ,x ,y ,z=0):
        self.position = np.array([[x] , [y], [z]])

