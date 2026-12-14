"""Discovery-safe demo order manager node for Restaurant Butler."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class OrderManager(Node):
    """Publishes demo table orders once robot_controller is discovered."""

    def __init__(self):
        super().__init__('order_manager')

        self.declare_parameter('orders', ['table1', 'table2', 'table3'])
        self.declare_parameter('batch_mode', True)

        self.publisher = self.create_publisher(String, '/order_request', 10)
        self.timer = self.create_timer(0.5, self.send_order)
        self.order_index = 0
        self.dispatched = False

        self.get_logger().info('Restaurant Order Manager Started')

    def send_order(self) -> None:
        if self.dispatched:
            return

        if self.publisher.get_subscription_count() == 0:
            self.get_logger().info(
                'Waiting for robot_controller subscriber...',
                throttle_duration_sec=2.0,
            )
            return

        orders = list(self.get_parameter('orders').value)
        batch_mode = bool(self.get_parameter('batch_mode').value)

        msg = String()
        if batch_mode:
            msg.data = ','.join(orders)
            self.publisher.publish(msg)
            self.get_logger().info(f'Sent batch order: {msg.data}')
            self.dispatched = True
            self.timer.cancel()
            return

        if self.order_index >= len(orders):
            self.get_logger().info('Demo orders completed')
            self.dispatched = True
            self.timer.cancel()
            return

        msg.data = orders[self.order_index]
        self.publisher.publish(msg)
        self.get_logger().info(f'New order sent for {msg.data}')
        self.order_index += 1


def main(args=None):
    rclpy.init(args=args)
    node = OrderManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
