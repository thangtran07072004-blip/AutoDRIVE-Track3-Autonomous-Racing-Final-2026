#!/usr/bin/env python3
"""Publish the unchanged V848 path for ROS2 bag recording; no actuator I/O."""
import csv
import hashlib
import io
import math
from pathlib import Path as FilePath

EXPECTED = '6e74e060697a11b940a56f7bd1374e8816e46519e093a65b9846bed9dcfa721d'
TOPIC = '/track3/endurance/global_path'
FRAME = 'track3_map'


def load_profile(path):
    text = path.read_text(encoding='utf-8')
    if hashlib.sha256(text.rstrip('\n').encode()).hexdigest() != EXPECTED:
        raise RuntimeError('V848 CSV hash mismatch; original profile required')
    rows = [tuple(float(row[k]) for k in ('x', 'y', 'yaw'))
            for row in csv.DictReader(io.StringIO(text))]
    if len(rows) != 714 or not all(math.isfinite(v) for row in rows for v in row):
        raise RuntimeError('Invalid V848 path')
    return rows


def build_path(rows, stamp):
    from nav_msgs.msg import Path
    from geometry_msgs.msg import PoseStamped
    msg = Path()
    msg.header.frame_id = FRAME
    msg.header.stamp = stamp
    for x, y, yaw in rows:
        p = PoseStamped()
        p.header.frame_id = FRAME
        p.header.stamp = stamp
        p.pose.position.x = x
        p.pose.position.y = y
        p.pose.orientation.z = math.sin(yaw / 2)
        p.pose.orientation.w = math.cos(yaw / 2)
        msg.poses.append(p)
    return msg


def main():
    import rclpy
    from nav_msgs.msg import Path
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    rows = load_profile(FilePath.home() / 'autodrive_ws/waypoints/Track3_FBX_Corrected_Velocity_Profile.csv')
    rclpy.init()
    node = None
    try:
        node = rclpy.create_node('track3_v848_rosbag_path_publisher')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        pub = node.create_publisher(Path, TOPIC, qos)
        def publish():
            pub.publish(build_path(rows, node.get_clock().now().to_msg()))
        timer = node.create_timer(1.0, publish)
        publish()
        print(f'V848 PATH READY | {TOPIC} | nav_msgs/msg/Path | {len(rows)} poses | frame={FRAME} | 1 Hz', flush=True)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
