# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32, String
from geometry_msgs.msg import Vector3, Twist, Point

import numpy as np
import cv2


class Debug(Node):

    def __init__(self):
        super().__init__('debug_node')

        cv2.namedWindow("Processed Image", cv2.WINDOW_AUTOSIZE)

        #Set up QoS Profiles for passing images over WiFi
        image_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )

        self.image_subscriber = self.create_subscription(
            CompressedImage,
            '/processed_image/compressed',
            self.image_callback,
            image_qos_profile
        )

        self.obstacle_subscriber = self.create_subscription(
            Vector3,
            '/obstacle_location',
            self.obstacle_info,
            10
        )

        self.state_subscriber = self.create_subscription(
            String,
            '/state_info',
            self.state_info,
            10
        )

        self.waypoint_subscriber = self.create_subscription(
            Point,
            '/waypoint_info',
            self.waypoint_info,
            10
        )

        self.location_subscriber = self.create_subscription(
            Point,
            '/location',
            self.location,
            10
        )

    def image_callback(self, image):
        np_arr = np.frombuffer(image.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        cv2.imshow("Processed Image", frame)
        # Cause a slight delay so image is displayed
        key=cv2.waitKey(50) #Use OpenCV keystroke grabber for delay.Done
        if key == ord('q'):
            cv2.destroyAllWindows()
            raise SystemExit
        
    def obstacle_info(self, msg):
        print("Obstacle: ", msg.x, " ", msg.y, " ", msg.z)
    
    def state_info(self, msg):
        print("State: ", msg.data)

    def waypoint_info(self, msg):
        print("Waypoint: ", msg.x, " ", msg.y)

    def location(self, msg):
        print("Location: ", msg.x, " ", msg.y)
    
        


def main():
    rclpy.init()
    node = Debug()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()
        