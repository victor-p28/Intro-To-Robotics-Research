# Ella Lawrence and Victor Sorgi Pedroso

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy


from geometry_msgs.msg import Vector3, Twist, Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, String


import numpy as np
import time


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


class goToGoal(Node):

    def __init__(self):
        super().__init__('go_to_goal')

        # *****************************************************************************
        # Set up any necessary PID stuff

        self.linear_kp = 1.5
        self.linear_ki = 0.0
        self.linear_kd = 0.15
        self.linear_speed_limit = 0.2

        self.angular_kp = 0.8
        self.angular_ki = 0.0
        self.angular_kd = 0.1
        self.angular_speed_limit = 1.2

        self.linear_PID = PID(self.linear_kp, self.linear_ki, self.linear_kd, self.linear_speed_limit)
        self.angular_PID = PID(self.angular_kp, self.angular_ki, self.angular_kd, self.angular_speed_limit)

        self.safe_pass_distance = 0.3

        # *****************************************************************************

        # *****************************************************************************
        # Set up stuff for way points and going to goal 
        self.goal1 = [1.5, 0.0]
        self.goal2 = [1.5, 1.4]
        self.goal3 = [0.0, 1.4]
        self.waypoints = [self.goal1, self.goal2, self.goal3]

        self.stop_distance = [0.1, 0.15, 0.2]
        self.stop_at_goal_time = 2

        self.robot_location = None
        self.robot_facing = None

        self.current_goal_idx = 0

        self.state = "GO_TO_GOAL"
        self.avoidance_waypoint = None
        self.after_avoidance_waypoint = None

        # *****************************************************************************

        # *****************************************************************************
        # initialize all other variables
        self.obstacle_location_x = None
        self.obstacle_location_y = None
        self.obstacle_width = None

        self.Init = True
        self.Init_pos = Point()
        self.Init_pos.x = 0.0
        self.Init_pos.y = 0.0
        self.Init_ang = 0.0
        self.globalPos = Point()

        self.current_time = self.get_clock().now()

        self.turn_direction = 1  # 1 for left, -1 for right
        # *****************************************************************************

        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        self.odom_subscriber = self.create_subscription(
            Odometry,
            '/odom',
            self.odom_info,
            10
        )
        self.obstacle_subscriber = self.create_subscription(
            Vector3,
            '/obstacle_location',
            self.obstacle_info,
            10
        )
        self.move_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.state_pub = self.create_publisher(
            String,
            '/state_info',
            10
        )

        self.waypoint_pub = self.create_publisher(
            Point,
            '/waypoint_info',
            10
        )

        self.location_pub = self.create_publisher(
            Point,
            '/location',
            10
        )
        # *****************************************************************************

        # *****************************************************************************
        # run a loop to control how often commands are sent
        self.timer = self.create_timer(0.2, self.control_loop)
        self.last_time = self.get_clock().now()
        # *****************************************************************************


    def odom_info(self, Odom):
        # Recieve the odometry information
        # convert it based off of the initial position
        # make sure the facing value is wrapped correctly

        print("Odom info" , Odom.pose.pose.position.x, Odom.pose.pose.position.y)

        position = Odom.pose.pose.position
        q = Odom.pose.pose.orientation
        orientation = np.arctan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))

        if self.Init:
            self.Init = False
            self.Init_pos = np.array([position.x, position.y])
            self.Init_ang = orientation

        pos_rel = np.array([position.x, position.y]) - self.Init_pos
        cos, sin = np.cos(-self.Init_ang), np.sin(-self.Init_ang)
        rotation = np.array([[cos, -sin],
                    [sin,  cos]])
        self.robot_location = rotation @ pos_rel

        self.robot_facing = orientation - self.Init_ang
        self.robot_facing = (self.robot_facing + np.pi) % (2 * np.pi) - np.pi

        self.location_pub.publish(Point(
            x=float(self.robot_location[0]),
            y=float(self.robot_location[1]),
            z=0.0
        ))

    def obstacle_info(self, msg):
        # get the information from the get_object_range node
        self.obstacle_location_x = msg.x
        self.obstacle_location_y = msg.y
        self.obstacle_width = msg.z


    def go_to_goal_logic(self):
        if self.robot_location is None or self.robot_facing is None:
            print("No robot location or facing")
            return

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9 
        self.last_time = now
        if dt <= 0.0 or dt > 0.2:
            dt = 0.2
        
        if self.current_goal_idx >= len(self.waypoints):
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
            self.state = "FINAL_GOAL_REACHED"
            self.state_pub.publish(String(data=self.state))
            return
        
        current_goal = self.waypoints[self.current_goal_idx]

        # calulate the linear error
        linear_error_to_goal = np.sqrt((current_goal[0] - self.robot_location[0])**2 
                                       + (current_goal[1] - self.robot_location[1])**2)
        
        # *****************************************************************************
        # for the angular error calculate in radians 
        # make sure it is between -pi and pi
        angular_error_to_goal = np.arctan2(current_goal[1] - self.robot_location[1], current_goal[0] - self.robot_location[0]) - self.robot_facing
        angular_error_to_goal = ((angular_error_to_goal + np.pi) % (2*np.pi)) - np.pi
        # *****************************************************************************
        print(f"Robot Location: {self.robot_location}, Robot Facing: {self.robot_facing}, Current Goal: {current_goal}")
        print(f"Linear Error to Goal: {linear_error_to_goal}, Angular Error to Goal: {angular_error_to_goal}")
        # *****************************************************************************
        # if the robot has gotten close enough to the goal, stop wait and reset the pid
        # this will also reset the robot to go to the next goal
        if abs(linear_error_to_goal) < .05:
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)

            self.state = "WAIT_AT_GOAL"
            self.current_time = self.get_clock().now()

            self.current_goal_idx += 1
            self.linear_PID.reset()
            self.angular_PID.reset()

            self.waypoint_pub.publish(Point(x=self.waypoints[self.current_goal_idx][0], y=self.waypoints[self.current_goal_idx][1], z=0.0))

            return
        # *****************************************************************************

        # *****************************************************************************
        # check if an obstacle is too close
        if self.obstacle_location_x is not None and self.obstacle_location_x < self.safe_pass_distance and self.obstacle_location_y < self.safe_pass_distance:
            self.state = "AVOID_OBSTACLE"
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
            self.linear_PID.reset()
            self.angular_PID.reset()

            if self.obstacle_location_x < 0.3:
                twist.linear.x = -0.1
                self.move_publisher.publish(twist)
                time.sleep(1)
                twist.linear.x = 0.0
                self.move_publisher.publish(twist)
            return
        # *****************************************************************************

        if abs(angular_error_to_goal) > np.pi/9:
            linear_velocity = 0.0
        else:
            linear_velocity = self.linear_PID.move(linear_error_to_goal, dt)

        if abs(angular_error_to_goal) > np.pi/9:
            angular_velocity = self.angular_PID.move(angular_error_to_goal, dt)
        else:
            angular_velocity = 0.0

        print(f"Linear Velocity: {linear_velocity}, Angular Velocity: {angular_velocity}")

        twist = Twist()
        twist.linear.x = linear_velocity
        twist.angular.z = angular_velocity
        self.move_publisher.publish(twist)

    
    def calculate_avoidance_waypoint(self):

        if self.obstacle_location_y < 0:
            offset = -0.65  
            self.turn_direction = -1
        else:
            offset = 0.65  
            self.turn_direction = 1

        x_r, y_r = self.robot_location
        theta = self.robot_facing

        waypoint_x = x_r + offset * abs(np.sin(theta))
        waypoint_y = y_r + offset * abs(np.cos(theta))

        return [waypoint_x, waypoint_y]
    
    def calculate_after_avoidance_waypoint(self):

        if self.current_goal_idx == 1:
            offset = 0.4 
        else:
            offset = -0.4

        # if self.turn_direction < 0:
        #     offset = -0.25  
        # else:
        #     offset = 0.25  

        x_r, y_r = self.robot_location
        theta = self.robot_facing

        waypoint_x = x_r + offset * abs(np.sin(theta))
        waypoint_y = y_r + offset * abs(np.cos(theta))

        return [waypoint_x, waypoint_y]


    def obstacle_avoidance_logic(self):
        twist = Twist()
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9 
        self.last_time = now
        if dt <= 0.0 or dt > 0.2:
            dt = 0.2

        if self.obstacle_location_x < 0.2 and self.current_goal_idx == 2:
            twist = Twist()
            twist.linear.x = -0.1
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
            time.sleep(2)
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
        
        if self.avoidance_waypoint is None:
            self.avoidance_waypoint = self.calculate_avoidance_waypoint()

        linear_error_to_goal = np.sqrt((self.avoidance_waypoint[0] - self.robot_location[0])**2 
                                       + (self.avoidance_waypoint[1] - self.robot_location[1])**2)
        
        # *****************************************************************************
        # for the angular error calculate in radians 
        # make sure it is between -pi and pi
        angular_error_to_goal = np.arctan2(self.avoidance_waypoint[1] - self.robot_location[1], self.avoidance_waypoint[0] - self.robot_location[0]) - self.robot_facing
        angular_error_to_goal = ((angular_error_to_goal + np.pi) % (2*np.pi)) - np.pi
        # *****************************************************************************

        # if self.obstacle_location_x is not None and self.obstacle_location_x < self.safe_pass_distance:
        #     self.avoidance_waypoint = self.calculate_avoidance_waypoint()
        #     return
        
        if linear_error_to_goal < 0.1:
            self.state = "AFTER_OBSTACLE"
            self.avoidance_waypoint = None
            self.linear_PID.reset()
            self.angular_PID.reset()
            return
        
        if abs(angular_error_to_goal) > np.pi/14:
            linear_velocity = 0.0
        else:
            linear_velocity = self.linear_PID.move(linear_error_to_goal, dt)

        if abs(angular_error_to_goal) > np.pi/14:
            angular_velocity = self.angular_PID.move(angular_error_to_goal, dt)
        else:
            angular_velocity = 0.0

        twist = Twist()
        twist.linear.x = linear_velocity
        twist.angular.z = angular_velocity
        self.move_publisher.publish(twist)

    def after_obstacle_logic(self):
        twist = Twist()
        if self.obstacle_location_x < 0.2 and self.current_goal_idx == 2:
            twist.linear.x = -0.1
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
            time.sleep(2)
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)

        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9 
        self.last_time = now
        if dt <= 0.0 or dt > 0.2:
            dt = 0.2
        
        if self.after_avoidance_waypoint is None:
            self.after_avoidance_waypoint = self.calculate_after_avoidance_waypoint()

        linear_error_to_goal = np.sqrt((self.after_avoidance_waypoint[0] - self.robot_location[0])**2 
                                       + (self.after_avoidance_waypoint[1] - self.robot_location[1])**2)
        
        # *****************************************************************************
        # for the angular error calculate in radians 
        # make sure it is between -pi and pi
        angular_error_to_goal = np.arctan2(self.after_avoidance_waypoint[1] - self.robot_location[1], self.after_avoidance_waypoint[0] - self.robot_location[0]) - self.robot_facing

        angular_error_to_goal = ((angular_error_to_goal + np.pi) % (2*np.pi)) - np.pi
        # *****************************************************************************

        if linear_error_to_goal < 0.1:
            self.state = "GO_TO_GOAL"
            self.after_avoidance_waypoint = None
            self.linear_PID.reset()
            self.angular_PID.reset()
            return
        
        if abs(angular_error_to_goal) > np.pi/14:
            linear_velocity = 0.0
        else:
            linear_velocity = self.linear_PID.move(linear_error_to_goal, dt)

        if abs(angular_error_to_goal) > np.pi/14:
            angular_velocity = self.angular_PID.move(angular_error_to_goal, dt)
        else:
            angular_velocity = 0.0

        twist = Twist()
        twist.linear.x = linear_velocity
        twist.angular.z = angular_velocity
        self.move_publisher.publish(twist)

    def control_loop(self):
        if self.robot_location is None or self.robot_facing is None:
            return
        
        self.state_pub.publish(String(data=self.state))

        if self.state == "WAIT_AT_GOAL":
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)

            if (self.get_clock().now() - self.current_time).nanoseconds * 1e-9 > self.stop_at_goal_time:
                self.state = "GO_TO_GOAL"

        
        elif self.state == "GO_TO_GOAL":
            self.go_to_goal_logic()
            self.waypoint_pub.publish(Point(x=self.waypoints[self.current_goal_idx][0] if self.current_goal_idx < len(self.waypoints) else 0.0, 
                                        y=self.waypoints[self.current_goal_idx][1] if self.current_goal_idx < len(self.waypoints) else 0.0))

        elif self.state == "AVOID_OBSTACLE":
            self.obstacle_avoidance_logic()
            self.waypoint_pub.publish(Point(x=self.avoidance_waypoint[0] if self.avoidance_waypoint is not None else 0.0, 
                                        y=self.avoidance_waypoint[1] if self.avoidance_waypoint is not None else 0.0))
            
        elif self.state == "AFTER_OBSTACLE":
            self.after_obstacle_logic()
            self.waypoint_pub.publish(Point(x=self.after_avoidance_waypoint[0] if self.after_avoidance_waypoint is not None else 0.0, 
                                        y=self.after_avoidance_waypoint[1] if self.after_avoidance_waypoint is not None else 0.0))

        elif self.state == "FINAL_GOAL_REACHED":
            twist = Twist()
            twist.linear.x = 0.0
            twist.angular.z = 0.0
            self.move_publisher.publish(twist)
            return
        

def main():
    rclpy.init()
    node = goToGoal()
    try:
        rclpy.spin(node)
    except Exception as e:
        print(e)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()