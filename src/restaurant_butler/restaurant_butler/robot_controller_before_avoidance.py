import math
from collections import deque

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class RobotController(Node):

    def __init__(self):
        super().__init__('robot_controller')

        self.cmd_pub = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10
        )

        self.scan_data = None

        self.order_sub = self.create_subscription(
            String, '/order_request', self.order_callback, 10
        )

        self.confirm_sub = self.create_subscription(
            String, '/customer_confirmation',
            self.confirmation_callback, 10
        )

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False

        self.order_queue = deque()
        self.current_table = None
        self.state = 'IDLE'
        self.goal_x = 0.0
        self.goal_y = 0.0

        self.table_positions = {
            'table1': ( -0.25, 2.3),
            'table2': ( -0.25, -0.2),
            'table3': ( -0.25, -2.7)
        }

        self.timer = self.create_timer(
            0.05, self.control_loop
        )

        self.get_logger().info('Robot Controller Started')
        self.get_logger().info('Waiting for odometry and orders')

    def odom_callback(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)

        self.yaw = math.atan2(sin_yaw, cos_yaw)
        self.odom_received = True

    def scan_callback(self, msg):
        self.scan_data = msg

    def order_callback(self, msg):
        table = msg.data.strip().lower()

        if table not in self.table_positions:
            self.get_logger().warning(
                f'Invalid table: {table}. Use table1, table2 or table3.'
            )
            return

        self.order_queue.append(table)

        self.get_logger().info(
            f'Order received for {table}'
        )

    def confirmation_callback(self, msg):
        answer = msg.data.strip().lower()

        if self.state == 'WAIT_KITCHEN':
            if answer in ('kitchen', 'yes', 'ready'):
                self.get_logger().info(
                    'Kitchen confirmation received'
                )

                tx, ty = self.table_positions[self.current_table]
                self.start_navigation(
                    tx, ty, 'NAV_TO_TABLE'
                )

        elif self.state == 'WAIT_TABLE':
            if answer in ('yes', 'no'):
                self.get_logger().info(
                    f'Customer confirmation received: {answer}'
                )

                self.start_navigation(
                    -1.7, 2.8, 'RETURN_TO_KITCHEN'
                )

    def start_navigation(self, x, y, state):
        self.goal_x = x
        self.goal_y = y
        self.state = state

        self.get_logger().info(
            f'{state}: moving to ({x:.2f}, {y:.2f})'
        )

    def stop_robot(self):
        msg = Twist()
        self.cmd_pub.publish(msg)

    def control_loop(self):

        if not self.odom_received:
            self.stop_robot()
            return

        if self.state == 'IDLE':
            self.stop_robot()

            if self.order_queue:
                self.current_table = self.order_queue.popleft()

                self.get_logger().info(
                    f'Going to kitchen for {self.current_table}'
                )

                self.start_navigation(
                    -1.7, 2.8, 'NAV_TO_KITCHEN'
                )

            return

        if self.state in (
            'NAV_TO_KITCHEN',
            'NAV_TO_TABLE',
            'RETURN_TO_KITCHEN',
            'RETURN_HOME'
        ):
            self.navigate()

    def navigate(self):

        # Stop until the first LiDAR scan arrives
        if self.scan_data is None:
            self.stop_robot()
            return

        scan = self.scan_data

        def sector_min(angle_start, angle_end):
            values = []

            for i, distance in enumerate(scan.ranges):
                angle = scan.angle_min + i * scan.angle_increment

                if angle_start <= angle <= angle_end:
                    if math.isfinite(distance):
                        values.append(distance)
                    else:
                        values.append(scan.range_max)

            return min(values) if values else scan.range_max

        # Check the area directly in front of the robot
        front = sector_min(-0.45, 0.45)

        if front < 0.65:
            left_clearance = sector_min(0.6, 1.7)
            right_clearance = sector_min(-1.7, -0.6)

            cmd = Twist()
            cmd.linear.x = 0.0

            if left_clearance >= right_clearance:
                cmd.angular.z = 0.5
                self.get_logger().info(
                    'Obstacle ahead. Turning left.'
                )
            else:
                cmd.angular.z = -0.5
                self.get_logger().info(
                    'Obstacle ahead. Turning right.'
                )

            self.cmd_pub.publish(cmd)
            return



        dx = self.goal_x - self.x
        dy = self.goal_y - self.y

        distance = math.sqrt(dx * dx + dy * dy)

        if distance < 0.12:
            self.stop_robot()

            self.get_logger().info(
                f'Reached destination: ({self.goal_x:.2f}, '
                f'{self.goal_y:.2f})'
            )

            if self.state == 'NAV_TO_KITCHEN':
                self.state = 'WAIT_KITCHEN'
                self.get_logger().info(
                    'Waiting for kitchen confirmation'
                )

            elif self.state == 'NAV_TO_TABLE':
                self.state = 'WAIT_TABLE'
                self.get_logger().info(
                    f'Arrived at {self.current_table}. '
                    'Waiting for customer confirmation'
                )

            elif self.state == 'RETURN_TO_KITCHEN':
                self.start_navigation(
                    0.0, 0.0, 'RETURN_HOME'
                )

            elif self.state == 'RETURN_HOME':
                self.state = 'IDLE'
                self.current_table = None
                self.get_logger().info(
                    'Returned HOME. Ready for next order.'
                )

            return

        target_yaw = math.atan2(dy, dx)
        angle_error = target_yaw - self.yaw

        angle_error = math.atan2(
            math.sin(angle_error),
            math.cos(angle_error)
        )

        cmd = Twist()

        cmd.angular.z = max(
            -0.8, min(0.8, 1.8 * angle_error)
        )

        if abs(angle_error) < 0.35:
            cmd.linear.x = min(
                0.35, 0.65 * distance
            )
        else:
            cmd.linear.x = 0.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)

    node = RobotController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
