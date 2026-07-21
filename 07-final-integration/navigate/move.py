# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy


from geometry_msgs.msg import Twist
from std_msgs.msg import Float32


import numpy as np
# import cv2


class PID:

    def __init__(self, kp, ki, kd, speed_limit = None):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        self.speed_limit = speed_limit

        self.total_error = 0.0
        self.last_error = 0.0

    def reset(self):
        self.total_error = 0.0
        self.last_error = 0.0

    def move(self, error, time_interval):

        if time_interval <= 0.0:
            time_interval = 1e-3

        self.total_error += error * time_interval

        p = self.kp * error
        i = self.ki * self.total_error
        d = self.kd * ((error - self.last_error) / time_interval)

        self.last_error = error

        u = p + i + d

        if self.speed_limit is not None:
            u = max(-self.speed_limit, min(self.speed_limit, u))

        return u
    

class MoveNode(Node):

    def __init__(self):
        super().__init__('move_node')

        # *****************************************************************************
        # Set up linear and angular PID
        self.linear_kp = 1.5
        self.linear_ki = 0.0
        self.linear_kd = 0.15

        self.angular_kp = 0.4
        self.angular_ki = 0.0
        self.angular_kd = 0.1
        
        self.speed_limit = 0.5
        self.angular_speed_limit = .8

        self.linearPID = PID(self.linear_kp, self.linear_ki, self.linear_kd, speed_limit=self.speed_limit)
        self.angularPID = PID(self.angular_kp, self.angular_ki, self.angular_kd, speed_limit=self.angular_speed_limit)

        

        self.target_range = 0.5
        self.angle_threshold = 3.0
        self.drive_angle = 8.0
        self.range_threshold = 0.05
        
        self.angle_data = 0.0
        self.range_data = 0.0

        # *****************************************************************************


def main():
    rclpy.init()
    node = MoveNode()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()