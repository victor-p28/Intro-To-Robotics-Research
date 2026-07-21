import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, QoSHistoryPolicy


from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Vector3

import numpy as np

class GetObjectRange(Node):
    
    def __init__(self):
        super().__init__('get_object_range_node')

        lidar_qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=10
        )

        # *****************************************************************************
        # Set up the subscriber and publisher to topics
        # This part is for the node communication
        self.lidar_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.get_range,
            lidar_qos_profile
        )

        self.obstacle_publisher = self.create_publisher(
            Vector3,
            '/obstacle_location',
            10
        )
        # *****************************************************************************
    def _seg_length(self, segment):
        """
        Calculate the length of a segment.
        :param segment: A 2D array of points representing the segment.
        :return: The length of the segment.
        """
        if segment is None or len(segment) < 2:
            return 0.0
        return np.linalg.norm(segment[-1] - segment[0])

    def get_range(self, lidar_data):
        # getting the lidar data
        ranges = np.array(lidar_data.ranges)
        angle_min = lidar_data.angle_min
        angle_increment = lidar_data.angle_increment

        # converting lidar data to coordinates
        theta = angle_min + np.arange(len(ranges)) * angle_increment
        r = np.array(ranges)

        # filter out invalid range values
        valid = np.isfinite(r) & (r > lidar_data.range_min) & (r < lidar_data.range_max)
        if not np.any(valid):
            return

        # limit robots view
        front_mask = (theta > -np.pi/6) & (theta < np.pi/6)
        mask = valid & front_mask
        if not np.any(mask):
            return

        theta = theta[mask]
        r = r[mask]
        print(f"Raw Ranges: {ranges}")
        print(f"Valid Ranges: {r}")

        # create segment
        x = r * np.cos(theta)
        y = r * np.sin(theta)
        points = np.vstack((x, y)).T
        if len(points) < 2:
            return

        r_median = float(np.median(r))
        threshold = max(0.05, 0.02 * r_median)
        segments = self.split_and_merge(points, threshold=threshold)
        if not segments:
            return
        
        # trying to remove walls
        segments = [s for s in segments if self._seg_length(s) < 2.0] or segments

        # closest seg
        closest_segment = min(segments, key=lambda s: np.min(np.linalg.norm(s, axis=1)))
        
        # publish the closest point 
        closest_point = closest_segment[np.argmin(np.linalg.norm(closest_segment, axis=1))]
        obstacle_msg = Vector3()
        obstacle_msg.x = float(closest_point[0])
        obstacle_msg.y = float(closest_point[1])
        obstacle_msg.z = 0.0
        self.obstacle_publisher.publish(obstacle_msg)


    # def fit_line(self, points):
    #     p0 = points.mean(axis=0)
    #     U, S, Vt = np.linalg.svd(points - p0, full_matrices=False)
    #     direction = Vt[0]
    #     n = np.array([-direction[1], direction[0]])
    #     n = n / np.linalg.norm(n)

    #     return p0, n

    def fit_line(self, points):
        if points is None or len(points) < 2:
            return None, None

        p0 = points.mean(axis=0)
        pts = points - p0

        # If points are (near) identical/collinear-with-zero-variance, bail
        if np.linalg.norm(np.std(pts, axis=0)) < 1e-6:
            return None, None

        try:
            _, _, Vt = np.linalg.svd(pts, full_matrices=False)
        except np.linalg.LinAlgError:
            return None, None

        direction = Vt[0]
        n = np.array([-direction[1], direction[0]], dtype=float)
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            return None, None
        n /= norm
        return p0, n

    def distance_point_to_line(self, point, p0, n):
        return np.abs(np.dot(point - p0, n))



    def split_and_merge(self, points, threshold):
        MIN_POINTS_PER_SEG = 3

        def rec(pts):
            if pts is None or len(pts) < 2:
                return []

            p0, n = self.fit_line(pts)
            if p0 is None:             
                return []

            distances = np.abs((pts - p0) @ n)
            max_idx = int(np.argmax(distances))
            max_distance = float(distances[max_idx])

            if max_distance < threshold:
                return [pts] if len(pts) >= MIN_POINTS_PER_SEG else []
            if max_idx == 0 or max_idx == len(pts) - 1:
                return [pts] if len(pts) >= MIN_POINTS_PER_SEG else []

            left_segments  = rec(pts[:max_idx + 1])
            right_segments = rec(pts[max_idx:])
            return left_segments + right_segments

        return rec(points)
        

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