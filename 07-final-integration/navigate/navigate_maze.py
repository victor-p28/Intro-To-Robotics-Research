import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped

from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge

from tensorflow import keras

import numpy as np
import time
import math
import cv2

class MazeNavigator(Node):

    def __init__(self):
        super().__init__('maze_navigator')
        
        lidar_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )
        
        image_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1
        )

        self.image_subscriber = self.create_subscription(
            Image,
            'Image_raw/compressed',
            self.image_callback,
            image_qos_profile
        )

        self.lidar_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            lidar_qos_profile
        )

        self.pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )

        self.nav_publisher = self.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )

        self.bridge = CvBridge()
        self.model = keras.models.load_model('/home/victor/turtlebot3_ws/src/FINAL/classification_model.keras')

        self.class_names = ['empty_wall', 'left', 'right', 'do_not_enter', 'stop', 'goal']

        self.current_pose = None
        self.current_sign = None
        self.last_sign = None
        self.near_wall = False
    
    def pose_callback(self, msg):
        print(f"Received pose: {msg.pose.pose.position.x}, {msg.pose.pose.position.y}")
        self.current_pose = msg.pose.pose


    def scan_callback(self, msg):
        print(f"Received scan: {msg}")
        ranges = np.array(msg.ranges)
        ranges = np.where(np.isfinite(ranges), ranges, np.inf)

        angle_min = msg.angle_min
        angle_increment = msg.angle_increment

        front_min_angle = -20.0*math.pi/180.0
        front_max_angle = 20.0*math.pi/180.0

        start_idx = int((front_min_angle - angle_min) / angle_increment)
        end_idx = int((front_max_angle - angle_min) / angle_increment)
        
        start_idx = max(0, start_idx)
        end_idx = min(len(ranges)-1, end_idx)

        front_ranges = ranges[start_idx:end_idx+1]
        
        min_front = np.min(front_ranges)

        wall_threshold = 0.5
        self.near_wall = min_front < wall_threshold 

    def image_callback(self, msg):
        print(f"Received image: {msg}")
        if self.current_pose is None:
            return
        if not self.near_wall:
            return
        
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        sign_label = self.predict_sign(cv_image)
        
        if sign_label is None or sign_label == 'empty_wall':
            return
        
        if sign_label != self.last_sign:
            self.get_logger().info(f'Detected sign: {sign_label}')
            self.last_sign = sign_label
            self.current_sign = sign_label 
            self.handle_sign(sign_label)
    
    def predict_sign(self, image):
        print(f"predict: {image}")
        cropped_sign = self.crop_sign(image)
        if cropped_sign is None:
            return None
        
        img = cv2.resize(cropped_sign, (128, 128))
        img = img.astype(np.float32) / 255.0
        img = np.expand_dims(img, axis=0)

        predictions = self.model.predict(img)
        probabilities = predictions[0]
        class_idx = int(np.argmax(probabilities))
        confidence = float(probabilities[class_idx])
        if confidence < 0.6:
            return None
        
        return self.class_names[class_idx]

    def crop_sign(self, image):
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)

        color_ranges = [
            (np.array([140, 80, 150]), np.array([170, 255, 255])),  # Pink
            (np.array([90, 80, 150]), np.array([130, 255, 255])),   # Blue
            (np.array([35, 80, 150]), np.array([85, 255, 255])),    # Green
            (np.array([0, 80, 150]), np.array([10, 255, 255])),     # Red lower
            (np.array([170, 80, 150]), np.array([180, 255, 255]))   # Red upper
        ]

        mask = np.zeros(hsv.shape[:2], dtype=np.uint8)
        for lower, upper in color_ranges:
            mask |= cv2.inRange(hsv, lower, upper)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            return None

        largest_contour = max(contours, key=cv2.contourArea)
        x,y,w,h = cv2.boundingRect(largest_contour)

        if w < 20 or h < 20:
            return None

        pad = 10
        x1 = max(0, x - pad)
        y1 = max(0, y - pad)
        x2 = min(image.shape[1], x + w + pad)
        y2 = min(image.shape[0], y + h + pad)

        cropped_sign = image[y1:y2, x1:x2]
        return cropped_sign
    
    def handle_sign(self, sign_label):
        print(f"handle: {sign_label}")
        if self.current_pose is None:
            return
        
        x = self.current_pose.position.x
        y = self.current_pose.position.y
        yaw = self.get_yaw_from_pose(self.current_pose)
        
        go_forward_distance = 0.5
        turn_left = math.pi / 2.0
        turn_right = -math.pi / 2.0
        turn_around = math.pi

        if sign_label is None:
            return
        elif sign_label == 'left':
            yaw += turn_left
        elif sign_label == 'right':
            yaw += turn_right
        elif sign_label == 'goal':
            self.get_logger().info('Goal reached!')
            return
        elif sign_label in ['do_not_enter', 'stop']:
            yaw += turn_around
        else:
            return
        
        goal_x = x + go_forward_distance * math.cos(yaw)
        goal_y = y + go_forward_distance * math.sin(yaw)

        self.send_goal(goal_x, goal_y, yaw)

    def send_goal(self, x, y, yaw):
        print(f"send: {x}, {y}")
        goal_msg = PoseStamped()

        goal_msg.header.frame_id = 'map'
        goal_msg.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.position.x = x
        goal_msg.pose.position.y = y
        goal_msg.pose.position.z = 0.0

        goal_msg.pose.orientation.x = 0.0
        goal_msg.pose.orientation.y = 0.0
        goal_msg.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.orientation.w = math.cos(yaw / 2.0)

        self.nav_publisher.publish(goal_msg)

    def get_yaw_from_pose(self, pose):
        q = pose.orientation
        # standard yaw from quaternion
        siny_c = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_c = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_c, cosy_c)

def main():
    rclpy.init()
    node = MazeNavigator()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()






