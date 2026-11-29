#!/usr/bin/env python3
import rclpy


from rclpy.node import Node
import math
from math import degrees
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy.time
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from custom_interface.msg import RobotPose

class PoseNode(Node):
    def __init__(self):
        super().__init__('pose')
        self.map_array = None
        self.map_info = None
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

        self.pose_pub = self.create_publisher(
            RobotPose,
            '/current_pose',
            path_qos
        )

        self.astar_refresh_timer = self.create_timer(0.05, self.pose_callback) # running at 20Hz
        self.get_logger().info("Timer created successfully")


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
        return grid_coord_x, grid_coord_y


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
        

    def pose_callback(self):
            if self.map_array is None:
                return

            pose = self.get_current_robot_pose('map', 'baselink') 
            if pose is None:
                pose = self.get_current_robot_pose('map', 'base_link')
            if pose is None:
                return            
            w_x, w_y, yaw, yaw_deg = pose
            grid_x, grid_y = self.convert_map_coord_to_grid(w_x, w_y)
            pose_msg = RobotPose()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = 'map'

            pose_msg.world_x = float(w_x)
            pose_msg.world_x = float(w_y)
            pose_msg.yaw = float(yaw)

            pose_msg.grid_x = int(grid_x)
            pose_msg.grid_y = int(grid_y)
            pose_msg.yaw_deg = int(yaw_deg)

            self.pose_pub.publish(pose_msg)      
            self.get_logger().info(f'Current pose world: x = {w_x}, y = {w_y}, yaw = {yaw}')
            self.get_logger().info(f'Current pose grid: x = {grid_x}, y = {grid_y}, yaw_deg = {yaw_deg}')


def main(args=None):
    rclpy.init(args=args)
    node = PoseNode()
    try:
        print("successfully spinning")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print("node destroyed")
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()


############################  #######################################
#       
#        from custom_interface.msg import RobotPose
#          
#        self.map_sub = self.create_subscription(
#            RobotPose,
#            '/current_pose',
#            self.pose_update_cb,
#            10
#        )
#
#       def pose_update_cb(self, msg: RobotPose):
#           self.x = msg.grid_x
#           self.y = msg.grid_y
#           self.yaw_deg = msg.yaw_deg
#
#
#
#
#
#
#
#
