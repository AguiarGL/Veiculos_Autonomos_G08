import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TransformStamped
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


class FakeScan(Node):

    def __init__(self):
        super().__init__('fake_scan')

        self.pub = self.create_publisher(
            LaserScan, '/right_laser/laserscan', 10
        )

        self.t0 = self.get_clock().now()
        self.create_timer(0.02, self.publish_scan)

        self.tf_static = StaticTransformBroadcaster(self)

        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'right_laser'
        tf.transform.translation.x = 1.8575
        tf.transform.translation.y = 0.76
        tf.transform.translation.z = 0.37
        tf.transform.rotation.z = math.sin(0.7854 / 2)
        tf.transform.rotation.w = math.cos(0.7854 / 2)

        self.tf_static.sendTransform(tf)

    def publish_scan(self):
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds * 1e-9

        obstacle = 5.0 + 3.5 * math.sin(0.3 * t)

        scan = LaserScan()
        scan.header.stamp = now.to_msg()
        scan.header.frame_id = 'right_laser'

        scan.angle_min = -3 * math.pi / 4
        scan.angle_max = 3 * math.pi / 4
        scan.angle_increment = (scan.angle_max - scan.angle_min) / 719
        scan.scan_time = 0.02

        scan.range_min = 0.1
        scan.range_max = 30.0

        for i in range(720):
            angle = scan.angle_min + i * scan.angle_increment
            r = min(8.0 / max(math.cos(angle), 0.001), 29.9)

            if abs(angle) < math.radians(10):
                r = min(r, obstacle)

            scan.ranges.append(r)

        self.pub.publish(scan)


def main():
    rclpy.init()
    node = FakeScan()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
