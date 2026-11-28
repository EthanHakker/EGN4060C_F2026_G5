#!/usr/bin/env python3
import rclpy

import heapq
from rclpy.node import Node
import math
from math import atan2, sqrt, radians, degrees
from geometry_msgs.msg import PoseStamped
from collections import deque
from nav_msgs.msg import OccupancyGrid
from nav_msgs.msg import Path
from std_msgs.msg import Bool
import numpy as np
import rclpy.time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

class PathPlanner(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.map_array = None
        self.map_info = None
        self.goal = None
        self.goal_sent = False
        self.tf_buffer = Buffer()
        self.tf_listenner = TransformListener(self.tf_buffer, self)

        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            10
        )

        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            path_qos
        )

        self.goal_reached_sub = self.create_subscription(
            Bool,
            '/goal_reached',
            self.goal_reached_callback,
            10
        )

        self.rate = self.create_rate(10)

        self.astar_refresh_timer = self.create_timer(2.0, self.astar_callback)


    def map_callback(self, msg: OccupancyGrid):    
        width = msg.info.width
        height = msg.info.height
        self.map_info = msg.info
        
        self.map_array = np.array(
            msg.data,
            dtype=np.int8
        ).reshape((height, width))

        self.get_logger().info('Map received...')

    def convert_map_coord_to_grid(self, coord_x, coord_y):
        grid_coord_x = int((coord_x - self.map_info.origin.position.x) / self.map_info.resolution)
        grid_coord_y = int((coord_y - self.map_info.origin.position.y) / self.map_info.resolution)
        return (grid_coord_x, grid_coord_y)

    def convert_grid_coord_to_map(self, coord_x, coord_y):
        map_coord_x = (coord_x + 0.5) * self.map_info.resolution + self.map_info.origin.position.x
        map_coord_y = (coord_y + 0.5) * self.map_info.resolution + self.map_info.origin.position.y
        return (map_coord_x, map_coord_y)

    def get_current_robot_pose(self, target_frame='map', source_frame='base_link'):
        try:
            t = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time()
            )

            x = t.transform.translation.x 
            y = t.transform.translation.y

            q = t.transform.rotation
            yaw = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx')[0]
            yaw_deg = degrees(yaw)

            
            return x, y, yaw, yaw_deg
        except TransformException as ex:
            self.get_logger().warn(f'Could not get transform: {ex}')
            return None

    def send_path(self, new_path, frame_id='map'):
        waypoints = []
        for item in new_path:
            x_coord, y_coord = item
            waypoints.append(self.convert_grid_coord_to_map(x_coord, y_coord))

        path_msg = Path()
        now = self.get_clock().now().to_msg()
        path_msg.header.stamp = now
        path_msg.header.frame_id = frame_id

        for x, y in waypoints:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = frame_id
            pose.pose.position.x = float(x)
            pose.pose.position.y = float(y)
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0  # Neutral orientation (yaw = 0)
            path_msg.poses.append(pose)

        self.path_pub.publish(path_msg)            
        self.get_logger().info(f'Published path')

    def astar_callback(self):
        if self.goal_sent is True or self.map_array is None:
            return

        pose = self.get_current_robot_pose('map', 'base_link') 
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')        
        grid_x, grid_y, yaw, yaw_deg = pose
        self.get_logger().info(f'Current pose: x = {grid_x}, y = {grid_y}, yaw = {yaw}')
        start = self.convert_map_coord_to_grid(grid_x, grid_y)
        goal = self.goal
        path = self.run_astar(self.map_array ,start, goal)

#        path = [
#            (0.0, 0.0),
#            (0.5, 0.0),
#            (0.5, 0.5),
#            (0.0, 0.5),
#            (0.0, 0.0)
#        ]

        self.send_path(path, 'map')
        self.goal_sent = True

    def run_astar(self, map, start, end):
        waypoints = []
        # A* code goes here
        return waypoints
        # waypoints should be list of tuples ex [(x, y), (x, y), ...]
        # start and goal are tuples (x_coord, y_coord)

    def select_new_goal(self):
        # code to select new goal to go to goes here.
        dummy = None

    def goal_reached_callback(self, msg: Bool):
        if msg.data:
            self.get_logger().info('Follower reports goal reached.')
            self.goal_sent = False
                        
def main(args=None):
    rclpy.init(args=args)
    node = PathPlanner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


 
