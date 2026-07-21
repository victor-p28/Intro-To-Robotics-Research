# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32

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

        self.debug_subscriber = self.create_subscription(
            CompressedImage,
            '/processed_image/compressed',
            self.image_callback,
            image_qos_profile
        )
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

    def image_callback(self, image):
        np_arr = np.frombuffer(image.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)

        cv2.imshow("Processed Image", frame)
        # Cause a slight delay so image is displayed
        key=cv2.waitKey(50) #Use OpenCV keystroke grabber for delay.Done
        if key == ord('q'):
            cv2.destroyAllWindows()
            raise SystemExit
        
    def turn_to_angle(self, angle_data):
        print("angle ", angle_data.data)


    def move_for_range(self, range_data):
        
        print("range ", range_data.data)



def main():
    rclpy.init()
    node = Debug()
    try:
        rclpy.spin(node)
    except:
        pass
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()