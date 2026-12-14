"""Optional automated kitchen preparation node for Restaurant Butler."""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class KitchenManager(Node):
    """Simulates kitchen food preparation and publishes /kitchen_ready."""

    def __init__(self):
        super().__init__('kitchen_manager')

        self.declare_parameter('prep_time_sec', 5.0)

        self.ready_pub = self.create_publisher(String, '/kitchen_ready', 10)
        self.create_subscription(
            String, '/kitchen_order', self.receive_order, 10
        )

        self.pending_order = None
        self.prep_started_sec = None

        self.timer = self.create_timer(0.5, self.prepare_food)
        self.get_logger().info('Restaurant Kitchen Manager Started')

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def receive_order(self, msg: String) -> None:
        order_text = msg.data.strip()
        if not order_text:
            return

        if self.pending_order is not None:
            if order_text != self.pending_order:
                self.pending_order = order_text
                self.get_logger().info(
                    f'Updated kitchen batch order: {self.pending_order}'
                )
            return

        self.pending_order = order_text
        self.prep_started_sec = self._now_sec()
        self.get_logger().info(
            f'Kitchen received order for {self.pending_order}. '
            'Food preparation started...'
        )

    def prepare_food(self) -> None:
        if self.pending_order is None or self.prep_started_sec is None:
            return

        prep_time = float(self.get_parameter('prep_time_sec').value)
        if self._now_sec() - self.prep_started_sec >= prep_time:
            msg = String()
            msg.data = 'ready'
            self.ready_pub.publish(msg)
            self.get_logger().info(f'Food ready for {self.pending_order}')
            self.pending_order = None
            self.prep_started_sec = None


def main(args=None):
    rclpy.init(args=args)
    node = KitchenManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
