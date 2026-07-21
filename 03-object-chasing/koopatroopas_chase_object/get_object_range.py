# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy


from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan


import numpy as np
# import cv2


class GetObjectRange(Node):

    def __init__(self):
        super().__init__('get_object_range_node')

        super().__init__('get_object_range_node')
        lidar_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )

        self.object_angle = None

        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        self.angle_subscriber = self.create_subscription(
            Float32,
            '/object_angle',
            self.get_angle,
            10
        )
        self.lidar_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.get_range,
            lidar_qos_profile
        )
        self.angle_publisher = self.create_publisher(
            Float32,
            '/target_angle',
            10
        )
        self.range_publisher = self.create_publisher(
            Float32,
            '/target_range',
            10
        )
        # *****************************************************************************

    def get_range(self, lidar_data):
        if self.object_angle is None or self.object_angle == 100.0:
            self.range_publisher.publish(Float32(data=0.0))
            self.angle_publisher.publish(Float32(data=0.0))
            return
        
        angle_rad = np.deg2rad(self.object_angle)

        # if not (lidar_data.angle_min <= angle_rad <= lidar_data.angle_max):
        #     self.range_publisher.publish(Float32(data=0.0))
        #     self.angle_publisher.publish(Float32(data=0.0))
        #     return

        angle_min = lidar_data.angle_min
        angle_increment = lidar_data.angle_increment
        index = int((angle_rad - angle_min) / angle_increment)

        # Give a range of indeces to consider
        index_range = 10
        index_start = max(0, index - index_range)
        index_end = min(len(lidar_data.ranges) - 1, index + index_range)
        
        window = np.array(lidar_data.ranges[index_start:index_end+1])
        valid_ranges = window[np.isfinite(window) & (window > 0.0)]

        if valid_ranges.size == 0:
            return

        object_range = np.min(valid_ranges)

        self.range_publisher.publish(Float32(data=float(object_range)))
        self.angle_publisher.publish(Float32(data=float(self.object_angle)))

    def get_angle(self, angle_data):
        self.object_angle = angle_data.data

def main():
    rclpy.init()
    node = GetObjectRange()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()