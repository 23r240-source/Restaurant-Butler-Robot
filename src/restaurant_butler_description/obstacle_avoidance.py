import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math


class ObstacleAvoidance(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        self.front = 10.0
        self.left = 10.0
        self.right = 10.0

        self.scan_received = False

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        self.cmd_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Restaurant Butler Obstacle Avoidance Started')

    def get_distance(self, scan, start_angle, end_angle):

        values = []

        for i, distance in enumerate(scan.ranges):

            angle = scan.angle_min + i * scan.angle_increment

            angle = math.atan2(math.sin(angle), math.cos(angle))

            if start_angle <= angle <= end_angle:

                if math.isfinite(distance):

                    if scan.range_min <= distance <= scan.range_max:
                        values.append(distance)

        return min(values) if values else scan.range_max

    def scan_callback(self, scan):

        self.front = self.get_distance(scan, -0.35, 0.35)

        self.left = self.get_distance(scan, 0.45, 1.35)

        self.right = self.get_distance(scan, -1.35, -0.45)

        self.scan_received = True

    def control_loop(self):

        cmd = Twist()

        if not self.scan_received:
            self.cmd_pub.publish(cmd)
            return

        if self.front > 0.65:

            cmd.linear.x = 0.22
            cmd.angular.z = 0.0

            self.get_logger().info(
                'Moving Forward',
                throttle_duration_sec=2.0
            )

        else:

            cmd.linear.x = 0.0

            if self.left > self.right:

                cmd.angular.z = 0.55

                self.get_logger().info(
                    'Obstacle Detected - Turning LEFT',
                    throttle_duration_sec=2.0
                )

            else:

                cmd.angular.z = -0.55

                self.get_logger().info(
                    'Obstacle Detected - Turning RIGHT',
                    throttle_duration_sec=2.0
                )

        self.cmd_pub.publish(cmd)


def main(args=None):

    rclpy.init(args=args)

    node = ObstacleAvoidance()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
