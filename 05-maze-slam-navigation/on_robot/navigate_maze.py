



# Ella Lawrence and Victor Sorgi Pedroso

# this code is for navigating the maze
#

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped, PoseStamped, PoseWithCovarianceStamped

import numpy as np
import time
import math

class MazeNavigator(Node):

    def __init__(self):
        super().__init__('maze_navigator')

        self.manual_mode = False

        if self.manual_mode:
            self.waypoints = [
                (0.4, 1.0, 0.0),
                (1.2, 1.0, 0.0),
                (0.5, -1.0, 0.0)
            ]
        else:
            self.waypoints = []

        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        if not self.manual_mode:
            self.goal_subscriber = self.create_subscription(
                PointStamped,
                '/clicked_point',
                self.clicked_point,
                10
            )
        self.pose_subscriber = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_info,
            10
        )

        self.nav_publisher = self.create_publisher(
            PoseStamped,
            '/goal_pose',
            10
        )
        # *****************************************************************************


        self.current_position = None
        self.goal_idx = 0
        self.goal_threshold = 0.2

        self.timer = self.create_timer(1.0, self.go_to_goal)


    def pose_info(self, msg):
        # update the current position of the robot
        self.current_position = msg.pose.pose
        print(f"Current position: {self.current_position.position.x}, {self.current_position.position.y}")

    def clicked_point(self, msg):
        # if not in manual mode, add the clicked points as waypoints
        if len(self.waypoints) == 3:
            return

        self.waypoints.append((msg.point.x, msg.point.y, msg.point.z))
        print(self.waypoints)

    def go_to_goal(self):
        # if len(self.waypoints) != 3:
        #     return

        # if self.goal_idx >= len(self.waypoints):
        #     return
        
        # if self.current_position is None:
        #     return

        if self.goal_idx >= len(self.waypoints):
            print("All goals reached.")
            return

        # Optional: wait until waypoints exist
        if len(self.waypoints) == 0 or self.current_position is None:
            return
        
        print("Navigating to goal...")
        print(f"Current point: {self.waypoints[self.goal_idx]}")
        
        goal_x, goal_y, goal_z = self.waypoints[self.goal_idx]
        current_x = self.current_position.position.x
        current_y = self.current_position.position.y

        if math.sqrt((current_x - goal_x) ** 2 + (current_y - goal_y) ** 2) <= self.goal_threshold:
            self.goal_idx += 1
            return
        
        # *****************************************************************************
        # set up the message to send to the navigation stack based on the goal
        new_goal = PoseStamped()

        new_goal.header.frame_id = 'map'
        new_goal.header.stamp = self.get_clock().now().to_msg()
        new_goal.pose.position.x = goal_x
        new_goal.pose.position.y = goal_y
        new_goal.pose.position.z = 0.0
        
        new_goal.pose.orientation.x = 0.0
        new_goal.pose.orientation.y = 0.0
        new_goal.pose.orientation.z = math.sin(goal_z / 2.0)
        new_goal.pose.orientation.w = math.cos(goal_z / 2.0)
        # *****************************************************************************


        self.nav_publisher.publish(new_goal)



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






