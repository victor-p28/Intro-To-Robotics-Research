# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy


from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Float32


import numpy as np
import cv2


class DetectObject(Node):

    def __init__(self):
        super().__init__('detect_object_node')

        #Set up QoS Profiles for passing images over WiFi
        image_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )

        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        self.image_subscriber = self.create_subscription(
            CompressedImage,
            '/image_raw/compressed',
            self.detect,
            image_qos_profile
        )
        self.angle_publisher = self.create_publisher(
            Float32,
            '/object_angle',
            10
        )
        self.debug_publisher = self.create_publisher(
            CompressedImage,
            '/processed_image/compressed',
            image_qos_profile
        )
        # *****************************************************************************

    def detect(self, img):

        # BGR color to be detected
        color = [0, 255, 255]

        # Convert BGR to HSV, and define range of color in HSV
        hsvC = cv2.cvtColor(np.array([[color]], dtype=np.uint8), cv2.COLOR_BGR2HSV)
        lower_limit = np.array([hsvC[0][0][0]-10, 50, 50], np.uint8)
        upper_limit = np.array([hsvC[0][0][0]+10, 255, 255], np.uint8)

        # Define the image capture
        np_arr = np.frombuffer(img.data, np.uint8)
        frame = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
        
        # Blur the image to reduce noise
        frame_blur = cv2.GaussianBlur(frame, (55, 55), 0)

        # Convert BGR to HSV and create a mask
        hsvImage = cv2.cvtColor(frame_blur, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsvImage, lower_limit, upper_limit)

        # Find contours of the specified color and get the largest one
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if contours:
            largest_contour = max(contours, key=cv2.contourArea)
            x, y, w, h = cv2.boundingRect(largest_contour)

            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 255, 0), 2)
            cv2.putText(frame, "Object", (x, y - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)

            # Calculate the center x coordinate of the bounding box
            center_x = float(x + (w / 2))

            # Convert our central coordinate to an angle
            angle = self.convert_to_angle(center_x, frame.shape[1])
            angle_msg = Float32()
            angle_msg.data = angle
            self.angle_publisher.publish(angle_msg)

        else:
            angle = 100.0
            angle_msg = Float32()
            angle_msg.data = angle
            self.angle_publisher.publish(angle_msg)

        _, buffer = cv2.imencode('.jpg', frame)
        msg = CompressedImage()
        msg.format = 'jpeg'
        msg.data = np.array(buffer).tobytes()
        self.debug_publisher.publish(msg)

    def convert_to_angle(self, x, image_width):

        picam_FOV = 62.2 # Pi Camera Field of View in degrees

        # Convert x coordinate to angle in degrees
        # angle = (x - image_width / 2) * (picam_FOV / image_width)
        angle = ((x - image_width / 2) / (image_width / 2)) * (picam_FOV / 2)

        return angle


def main():
    rclpy.init()
    node = DetectObject()
    try:
        rclpy.spin(node)
    except:
        pass
    node.destroy_node()
    rclpy.shutdown()



if __name__ == '__main__':
    main()
