import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, TransformStamped
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster


class Track3TF(Node):

    def __init__(self):
        super().__init__('track3_tf_broadcaster')

        self.position = None
        self.orientation = None

        self.ips_stamp = None
        self.imu_stamp = None

        self.last_sent = -1
        self.new_ips = False
        self.new_imu = False

        self.broadcaster = TransformBroadcaster(self)

        self.create_subscription(
            Point,
            '/autodrive/f1tenth_1/ips',
            self.ips_callback,
            10
        )

        self.create_subscription(
            Imu,
            '/autodrive/f1tenth_1/imu',
            self.imu_callback,
            10
        )

        self.get_logger().info(
            'Track3 TF broadcaster ready'
        )

    def ips_callback(self, msg):
        self.position = msg
        self.ips_stamp = self.get_clock().now()
        self.new_ips = True
        self.publish_tf()

    def imu_callback(self, msg):
        self.orientation = msg.orientation
        self.imu_stamp = self.get_clock().now()
        self.new_imu = True
        self.publish_tf()

    def publish_tf(self):

        if not (self.new_ips and self.new_imu):
            return

        difference = abs(
            self.ips_stamp.nanoseconds
            - self.imu_stamp.nanoseconds
        ) / 1e9

        if difference > 0.30:
            return

        stamp = min(
            self.ips_stamp,
            self.imu_stamp,
            key=lambda t: t.nanoseconds
        )

        if stamp.nanoseconds <= self.last_sent:
            return

        tf = TransformStamped()

        tf.header.stamp = stamp.to_msg()
        tf.header.frame_id = 'map'
        tf.child_frame_id = 'f1tenth_1'

        tf.transform.translation.x = self.position.x
        tf.transform.translation.y = self.position.y
        tf.transform.translation.z = self.position.z

        tf.transform.rotation = self.orientation

        self.broadcaster.sendTransform(tf)

        self.last_sent = stamp.nanoseconds
        self.new_ips = False
        self.new_imu = False


def main():
    rclpy.init()
    node = Track3TF()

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