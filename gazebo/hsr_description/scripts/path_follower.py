import math
import rclpy
import rclpy.time
import rclpy.duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from math import atan2, sqrt, radians, degrees
from nav_msgs.msg import Path
from std_msgs.msg import Bool
from geometry_msgs.msg import Twist
from scipy.spatial.transform import Rotation

class PathFollowerNode(Node):
    def __init__(self):
        super().__init__('path_follower')

        path_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.path_sub = self.create_subscription(
            Path,
            '/planned_path',
            self.path_callback,
            path_qos
        )
        
        self.vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            qos_profile=10
        )

        self.goal_reached_pub = self.create_publisher(Bool, '/goal_reached', 10)
        self.goal_completed = True

        self.rate = self.create_rate(10)

        self.waypoints = []
        self.current_idx = 0
        self.control_timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.tf_buffer = Buffer()
        self.tf_listenner = TransformListener(self.tf_buffer, self)

        self.Kp_linear = 0.8
        self.Kp_angular = 1.2

    def path_callback(self, msg: Path):
        # Extract (x, y) coordinates from PoseStamped array
        self.waypoints = [
            (p.pose.position.x, p.pose.position.y) for p in msg.poses
        ]
        self.current_idx = 0
        self.goal_completed = False
        self.get_logger().info(f'Received new path with {len(self.waypoints)} goals.')

    def control_loop(self):
        if not self.waypoints or self.current_idx >= len(self.waypoints):
            self.stop()
            if not self.goal_completed:
                msg = Bool()
                msg.data = True
                self.goal_reached_pub.publish(msg)
                self.goal_completed = True
            return

        target_x, target_y = self.waypoints[self.current_idx]
        pose = self.get_current_robot_pose('map', 'baselink')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        if pose is None:
            pose = self.get_current_robot_pose('map', 'base_link')
        x, y, yaw_deg = pose    
        distance_to_goal = sqrt((target_x - x)**2 + (target_y - y)**2)
        desired_angle = atan2(target_y - y, target_x - x)
        desired_angle_deg = math.degrees(desired_angle)
        error_deg = (desired_angle_deg - yaw_deg + 180.0) % 360.0 - 180.0
        if distance_to_goal < 0.15:
            self.current_idx = self.current_idx + 1
        else:
            move_cmd = Twist()
            # TODO: Calculate the linear velocity based on the distance error
            heading_scale = max(0.0, math.cos(math.radians(error_deg)))
            move_cmd.linear.x = distance_to_goal * self.Kp_linear * heading_scale

            # TODO: Calculate the angular velocity based on the angle error
            move_cmd.angular.z = radians(error_deg) * self.Kp_angular

            # Limit the velocities for safety (max linear and angular speed)
            move_cmd.linear.x = max(0.0, min(move_cmd.linear.x, 0.3))  # Max linear speed: 0.3 m/s
            move_cmd.angular.z = max(-0.5, min(move_cmd.angular.z, 0.5))  # Max angular speed: 0.2rad/s

            # Publish the velocity command to move the robot
            self.vel_pub.publish(move_cmd)
            self.get_logger().info(f"linear velocity: {move_cmd.linear.x}")
            self.get_logger().info(f"angular velocity: {move_cmd.angular.z}") 


    def get_current_robot_pose(self, target_frame='map', source_frame='base_link'):
        try:
            t = self.tf_buffer.lookup_transform(
                target_frame,
                source_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.2)
            )

            x = t.transform.translation.x 
            y = t.transform.translation.y

            q = t.transform.rotation
            yaw_deg = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_euler('zyx',degrees=True)[0]
            return x, y, yaw_deg    
        except TransformException as ex:
            self.get_logger().warn(f'Could not get transform: {ex}')
            return None

    def stop(self):
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0
        stop_cmd.angular.z = 0.0
        self.vel_pub.publish(stop_cmd)        


def main(args=None):
    rclpy.init(args=args)
    node = PathFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()    
