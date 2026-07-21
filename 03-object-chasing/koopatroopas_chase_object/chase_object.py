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


class ChaseObject(Node):

    def __init__(self):
        super().__init__('chase_object_node')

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


        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        self.angle_subscriber = self.create_subscription(
            Float32,
            '/target_angle',
            self.turn_to_angle,
            10
        )
        self.range_subscriber = self.create_subscription(
            Float32,
            '/target_range',
            self.move_for_range,
            10
        )
        self.rotate_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )
        # *****************************************************************************

        
        # *****************************************************************************
        # run a loop to control how often commands are sent
        self.timer = self.create_timer(0.05, self.control_loop)
        self.last_time = self.get_clock().now()
        # *****************************************************************************

    def turn_to_angle(self, angle_data):
        self.angle_data = float(angle_data.data)

    def move_for_range(self, range_data):
        self.range_data = float(range_data.data)

    def control_loop(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9 
        self.last_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.05
            
        angle_error = self.angle_data
        range_error = self.range_data - self.target_range

        
        if abs(angle_error) < self.angle_threshold:
            self.angularPID.reset()
            angular_twist = 0.0
        else:
            angular_twist = -self.angularPID.move(angle_error, dt)
        
        
        if abs(angle_error) > self.drive_angle:
            self.linearPID.reset()
            linear_twist = 0.0
        else:
            linear_twist = self.linearPID.move(range_error, dt)

        linear_twist = max(-self.speed_limit, min(self.speed_limit, linear_twist))  
        angular_twist = max(-self.angular_speed_limit, min(self.angular_speed_limit, angular_twist))


        twist = Twist() 
        twist.angular.z = float(angular_twist)
        twist.linear.x = float(linear_twist)
        self.rotate_publisher.publish(twist)


def main():
    rclpy.init()
    node = ChaseObject()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()
