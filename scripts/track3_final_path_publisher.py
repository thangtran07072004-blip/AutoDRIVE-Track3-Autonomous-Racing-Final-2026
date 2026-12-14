from pathlib import Path
from math import sin, cos
import csv

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy

from nav_msgs.msg import Path as RosPath
from geometry_msgs.msg import PoseStamped


class Track3PathPublisher(Node):

    def __init__(self):
        super().__init__('track3_path_publisher')

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.publisher = self.create_publisher(
            RosPath, '/track3/global_path', qos
        )

        file = Path.home() / (
            'autodrive_ws/waypoints/'
            'Track3_FBX_Corrected_Velocity_Profile.csv'
        )

        with file.open() as f:
            self.points = list(csv.DictReader(f))

        if len(self.points) < 3:
            raise RuntimeError('Invalid waypoint file')

        self.timer = self.create_timer(
            1.0, self.publish_path
        )

        self.get_logger().info(
            f'Loaded {len(self.points)} waypoints'
        )

        self.get_logger().info(
            'Publishing /track3/global_path'
        )

    def publish_path(self):

        msg = RosPath()

        msg.header.frame_id = 'track3_map'
        msg.header.stamp = self.get_clock().now().to_msg()

        for point in self.points + self.points[:1]:

            pose = PoseStamped()
            pose.header = msg.header

            pose.pose.position.x = float(point['x'])
            pose.pose.position.y = float(point['y'])
            pose.pose.position.z = 0.05

            yaw = float(point['yaw'])

            pose.pose.orientation.z = sin(yaw / 2)
            pose.pose.orientation.w = cos(yaw / 2)

            msg.poses.append(pose)

        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = Track3PathPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
