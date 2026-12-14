"""ROS 2 node controlling the Restaurant Butler robot."""

import json
import math
from typing import Dict, List, Optional, Tuple

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

from restaurant_butler.butler_fsm import ButlerConfig, ButlerFSM
from restaurant_butler.path_planner import AStarPlanner


class RobotController(Node):
    """Bridges ROS 2 topics, services, parameters, and LiDAR navigation with ButlerFSM."""

    def __init__(self):
        super().__init__('robot_controller')

        self._declare_parameters()
        config = self._load_config_from_params()

        self.fsm = ButlerFSM(
            config=config,
            status_callback=self.publish_status,
            kitchen_order_callback=self.publish_kitchen_order,
        )

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/order_status', 10)
        self.state_pub = self.create_publisher(String, '/butler_state', 10)
        self.kitchen_order_pub = self.create_publisher(
            String, '/kitchen_order', 10
        )
        self.tf_broadcaster = TransformBroadcaster(self)

        # Subscriptions
        self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.create_subscription(
            String, '/order_request', self.order_callback, 10
        )
        self.create_subscription(
            String, '/order_cancel', self.cancel_callback, 10
        )
        self.create_subscription(
            String, '/kitchen_ready', self.kitchen_confirm_callback, 10
        )
        self.create_subscription(
            String, '/kitchen_confirm', self.kitchen_confirm_callback, 10
        )
        self.create_subscription(
            String, '/table_confirm', self.table_confirm_callback, 10
        )

        # Services
        self.create_service(
            Trigger, '/butler/confirm_kitchen', self.srv_confirm_kitchen
        )
        self.create_service(
            Trigger, '/butler/confirm_table', self.srv_confirm_table
        )
        self.create_service(
            Trigger, '/butler/cancel_all', self.srv_cancel_all
        )
        self.create_service(
            Trigger, '/butler/return_home', self.srv_return_home
        )
        self.create_service(
            SetBool, '/butler/set_auto_confirm', self.srv_set_auto_confirm
        )

        self.add_on_set_parameters_callback(self._on_parameter_update)

        # Odometry & scan state
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.odom_received = False
        self.scan: Optional[LaserScan] = None

        # Obstacle-avoidance memory
        self.avoid_direction = 1.0
        self.avoiding = False
        self.last_steer_dir = 0.0
        self.last_nav_goal: Optional[Tuple[float, float]] = None

        # Global A* navigation state.
        self.path_planner = AStarPlanner(
            resolution=0.10,
            robot_clearance=0.33,
        )
        self.nav_path: Optional[List[Tuple[float, float]]] = None
        self.nav_waypoint_index = 0
        self.smooth_lin = 0.0
        self.smooth_ang = 0.0

        self.control_timer = self.create_timer(0.05, self.control_loop)
        self.state_timer = self.create_timer(0.5, self.publish_state_snapshot)

        self.get_logger().info('Restaurant Butler Controller Started')
        self.publish_status('Robot ready for customer orders')

    def _declare_parameters(self) -> None:
        self.declare_parameter('home_position', [0.0, 0.0])
        self.declare_parameter('kitchen_position', [-2.8, 1.9])
        self.declare_parameter('table_names', ['table1', 'table2', 'table3'])
        self.declare_parameter('table_x', [0.15, 0.15, 0.15])
        self.declare_parameter('table_y', [2.3, -0.2, -2.7])
        self.declare_parameter('require_kitchen_confirm', True)
        self.declare_parameter('require_table_confirm', True)
        self.declare_parameter('kitchen_timeout_sec', 20.0)
        self.declare_parameter('table_timeout_sec', 20.0)
        self.declare_parameter('auto_dwell_sec', 2.0)
        self.declare_parameter('goal_tolerance', 0.20)
        self.declare_parameter('max_linear_speed', 0.28)
        self.declare_parameter('max_angular_speed', 0.75)
        self.declare_parameter('publish_tf', True)

    def _load_config_from_params(self) -> ButlerConfig:
        home = self.get_parameter('home_position').value
        kitchen = self.get_parameter('kitchen_position').value
        names = list(self.get_parameter('table_names').value)
        xs = list(self.get_parameter('table_x').value)
        ys = list(self.get_parameter('table_y').value)

        table_positions: Dict[str, Tuple[float, float]] = {}
        for name, tx, ty in zip(names, xs, ys):
            table_positions[str(name).strip().lower()] = (float(tx), float(ty))

        return ButlerConfig(
            home_position=(float(home[0]), float(home[1])),
            kitchen_position=(float(kitchen[0]), float(kitchen[1])),
            table_positions=table_positions,
            require_kitchen_confirm=bool(
                self.get_parameter('require_kitchen_confirm').value
            ),
            require_table_confirm=bool(
                self.get_parameter('require_table_confirm').value
            ),
            kitchen_timeout_sec=float(
                self.get_parameter('kitchen_timeout_sec').value
            ),
            table_timeout_sec=float(
                self.get_parameter('table_timeout_sec').value
            ),
            auto_dwell_sec=float(self.get_parameter('auto_dwell_sec').value),
        )

    def _on_parameter_update(self, params: List[Parameter]):
        from rcl_interfaces.msg import SetParametersResult

        for param in params:
            if param.name == 'require_kitchen_confirm':
                self.fsm.config.require_kitchen_confirm = bool(param.value)
            elif param.name == 'require_table_confirm':
                self.fsm.config.require_table_confirm = bool(param.value)
            elif param.name == 'kitchen_timeout_sec':
                self.fsm.config.kitchen_timeout_sec = float(param.value)
            elif param.name == 'table_timeout_sec':
                self.fsm.config.table_timeout_sec = float(param.value)
            elif param.name == 'auto_dwell_sec':
                self.fsm.config.auto_dwell_sec = float(param.value)

        self.publish_state_snapshot()
        return SetParametersResult(successful=True)

    def _now_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def publish_status(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.status_pub.publish(msg)
        self.get_logger().info(text)
        self.publish_state_snapshot()

    def publish_kitchen_order(self, orders: List[str]) -> None:
        msg = String()
        msg.data = ','.join(orders)
        self.kitchen_order_pub.publish(msg)

    def publish_state_snapshot(self) -> None:
        snap = self.fsm.snapshot()
        snap['position'] = [round(self.x, 3), round(self.y, 3)]
        snap['yaw'] = round(self.yaw, 3)
        msg = String()
        msg.data = json.dumps(snap)
        self.state_pub.publish(msg)

    def odom_callback(self, msg: Odometry) -> None:
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        sin_yaw = 2.0 * (q.w * q.z + q.x * q.y)
        cos_yaw = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.yaw = math.atan2(sin_yaw, cos_yaw)
        self.odom_received = True

        if self.get_parameter('publish_tf').value:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = msg.header.stamp
            tf_msg.header.frame_id = msg.header.frame_id or 'odom'
            tf_msg.child_frame_id = msg.child_frame_id or 'base_footprint'
            tf_msg.transform.translation.x = self.x
            tf_msg.transform.translation.y = self.y
            tf_msg.transform.translation.z = msg.pose.pose.position.z
            tf_msg.transform.rotation = q
            self.tf_broadcaster.sendTransform(tf_msg)

    def scan_callback(self, msg: LaserScan) -> None:
        self.scan = msg

    def order_callback(self, msg: String) -> None:
        tables = ButlerFSM.parse_tables(msg.data)
        accepted, invalid = self.fsm.submit_orders(tables, self._now_sec())
        if invalid:
            valid_list = ', '.join(self.fsm.config.table_positions.keys())
            self.get_logger().warning(
                f'Ignored invalid table(s) {invalid}. Valid: {valid_list}'
            )
        if not accepted and not invalid:
            self.get_logger().warning('Received empty order request.')

    def cancel_callback(self, msg: String) -> None:
        targets = ButlerFSM.parse_tables(msg.data)
        ok, detail = self.fsm.cancel_orders(targets)
        if not ok:
            self.get_logger().warning(f'Cancel notice: {detail}')

    def kitchen_confirm_callback(self, msg: String) -> None:
        answer = msg.data.strip().lower()
        if answer in ('ready', 'yes', 'confirm', 'ok', 'prepared'):
            ok, detail = self.fsm.confirm_kitchen()
            if not ok:
                self.get_logger().info(f'Kitchen confirmation ignored: {detail}')

    def table_confirm_callback(self, msg: String) -> None:
        ok, detail = self.fsm.confirm_table(msg.data)
        if not ok:
            self.get_logger().info(f'Table confirmation ignored: {detail}')

    def srv_confirm_kitchen(self, _req, resp):
        resp.success, resp.message = self.fsm.confirm_kitchen()
        return resp

    def srv_confirm_table(self, _req, resp):
        resp.success, resp.message = self.fsm.confirm_table()
        return resp

    def srv_return_home(self, _req, resp):
        resp.success, resp.message = self.fsm.request_return_home()
        return resp

    def srv_cancel_all(self, _req, resp):
        resp.success, resp.message = self.fsm.cancel_orders(['all'])
        return resp

    def srv_set_auto_confirm(self, req, resp):
        auto = bool(req.data)
        self.fsm.config.require_kitchen_confirm = not auto
        self.fsm.config.require_table_confirm = not auto
        mode_name = 'AUTO (no confirmation)' if auto else 'MANUAL (confirm + timeout)'
        self.publish_status(f'Confirmation mode switched to {mode_name}')
        resp.success = True
        resp.message = f'Mode set to {mode_name}'
        return resp

    def stop_robot(self) -> None:
        self.smooth_lin = 0.0
        self.smooth_ang = 0.0
        self.cmd_pub.publish(Twist())

    def _publish_smooth_cmd(self, target_lin: float, target_ang: float) -> None:
        alpha = 0.2
        self.smooth_lin += alpha * (target_lin - self.smooth_lin)
        self.smooth_ang += alpha * (target_ang - self.smooth_ang)
        cmd = Twist()
        cmd.linear.x = self.smooth_lin
        cmd.angular.z = self.smooth_ang
        self.cmd_pub.publish(cmd)

    @staticmethod
    def normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _get_scan_samples(self) -> List[Tuple[float, float]]:
        if self.scan is None:
            return []

        samples: List[Tuple[float, float]] = []
        scan = self.scan
        for i, distance in enumerate(scan.ranges):
            angle = self.normalize_angle(
                scan.angle_min + i * scan.angle_increment
            )
            if math.isfinite(distance):
                if scan.range_min <= distance <= scan.range_max:
                    samples.append((angle, distance))
            elif distance == float('inf'):
                samples.append((angle, scan.range_max))
        return samples

    def _sector_distance(
        self, samples: List[Tuple[float, float]], start: float, end: float
    ) -> float:
        if self.scan is None:
            return 0.0
        values = [dist for ang, dist in samples if start <= ang <= end]
        return min(values) if values else self.scan.range_max

    def _select_clear_heading(
        self,
        samples: List[Tuple[float, float]],
        goal_error: float,
        distance: float,
    ) -> Optional[float]:
        """Keep LiDAR steering close to the collision-free A* route."""

        if not samples:
            return goal_error

        best_theta = None
        best_cost = float("inf")

        # Limit steering deviation from the A* waypoint to 20 degrees.
        max_deviation = 0.35
        angular_step = 0.025

        # Match the planner's conservative obstacle clearance.
        clearance = 0.33
        sensor_cone = 0.20

        steps = int(max_deviation / angular_step)

        for step in range(-steps, steps + 1):
            offset = step * angular_step
            theta = self.normalize_angle(goal_error + offset)

            blocked = any(
                dist < clearance
                for ang, dist in samples
                if abs(self.normalize_angle(ang - theta)) <= sensor_cone
            )

            if blocked:
                continue

            # Strongly prefer following the planned waypoint direction.
            cost = abs(offset)

            if self.last_steer_dir != 0.0:
                direction = 1.0 if offset > 0 else -1.0
                if direction == self.last_steer_dir:
                    cost -= 0.003

            if cost < best_cost:
                best_cost = cost
                best_theta = theta

        return best_theta

    def control_loop(self) -> None:
        if not self.odom_received or self.scan is None:
            self.stop_robot()
            return

        now_sec = self._now_sec()
        self.fsm.tick(now_sec)

        if self.fsm.state in ('IDLE', 'WAIT_KITCHEN', 'WAIT_TABLE'):
            self.stop_robot()
            self.avoiding = False
            self.last_steer_dir = 0.0
            return

        if self.fsm.state in (
            'NAV_TO_KITCHEN',
            'NAV_TO_TABLE',
            'RETURN_TO_KITCHEN',
            'RETURN_HOME',
        ):
            self._navigate(now_sec)

    def _navigate(self, now_sec: float) -> None:
        """Follow a global A* route with local LiDAR obstacle avoidance."""
        goal = (float(self.fsm.goal[0]), float(self.fsm.goal[1]))

        # Plan once whenever the FSM changes destination.
        if goal != self.last_nav_goal:
            self.avoiding = False
            self.last_steer_dir = 0.0
            self.last_nav_goal = goal
            self.nav_waypoint_index = 0

            self.nav_path = self.path_planner.plan(
                (self.x, self.y), goal
            )

            if self.nav_path is None:
                self.get_logger().error(
                    f"No collision-free A* route found from "
                    f"({self.x:.2f}, {self.y:.2f}) to "
                    f"({goal[0]:.2f}, {goal[1]:.2f}). Robot stopped."
                )
                self.stop_robot()
                return

            self.get_logger().info(
                f"A* route planned to {goal}: "
                f"{len(self.nav_path)} waypoints"
            )

        # Check arrival at the actual FSM destination.
        goal_distance = math.hypot(
            goal[0] - self.x,
            goal[1] - self.y,
        )

        tol = float(self.get_parameter('goal_tolerance').value)

        if goal_distance <= tol:
            self.stop_robot()
            self.avoiding = False
            self.last_steer_dir = 0.0
            self.nav_path = None
            self.nav_waypoint_index = 0
            self.fsm.on_arrived_at_goal(now_sec)
            return

        if not self.nav_path:
            self.stop_robot()
            return

        # Advance past intermediate waypoints once reached.
        waypoint_tolerance = 0.12

        while self.nav_waypoint_index < len(self.nav_path) - 1:
            waypoint = self.nav_path[self.nav_waypoint_index]

            waypoint_distance = math.hypot(
                waypoint[0] - self.x,
                waypoint[1] - self.y,
            )

            if waypoint_distance <= waypoint_tolerance:
                self.nav_waypoint_index += 1
            else:
                break

        # Navigate towards the current A* waypoint.
        target = self.nav_path[self.nav_waypoint_index]

        dx = target[0] - self.x
        dy = target[1] - self.y
        distance = math.hypot(dx, dy)

        samples = self._get_scan_samples()
        front = self._sector_distance(samples, -0.38, 0.38)
        left = self._sector_distance(samples, 0.45, 1.5)
        right = self._sector_distance(samples, -1.5, -0.45)

        target_yaw = math.atan2(dy, dx)
        goal_error = self.normalize_angle(target_yaw - self.yaw)

        max_lin = float(self.get_parameter('max_linear_speed').value)
        max_ang = float(self.get_parameter('max_angular_speed').value)

        cmd = Twist()

        # Follow the A* waypoint while selecting a locally safe
        # direction using LiDAR. Do not repeatedly stop and replan
        # merely because the direct heading is temporarily blocked.

        best_theta = self._select_clear_heading(
            samples, goal_error, distance
        )

        if best_theta is None:
            self.stop_robot()

            previous_log = getattr(
                self, "_last_blocked_log_sec", -1e9
            )

            if now_sec - previous_log >= 2.0:
                self._last_blocked_log_sec = now_sec
                self.get_logger().warning(
                    "No collision-free local heading available. "
                    "Robot stopped for safety."
                )
            return

        steer_offset = abs(
            self.normalize_angle(best_theta - goal_error)
        )

        self.avoiding = steer_offset > 0.15

        if abs(best_theta) > 0.15:
            self.last_steer_dir = (
                1.0 if best_theta > 0.0 else -1.0
            )

        if abs(best_theta) < 0.04:
            cmd.angular.z = 0.0
        else:
            cmd.angular.z = max(
                -max_ang,
                min(max_ang, 1.2 * best_theta),
            )

        turn_scale = max(
            0.0,
            1.0 - abs(best_theta) / 1.0,
        )

        cmd.linear.x = min(
            max_lin,
            0.55 * distance,
        ) * turn_scale

        if min(left, right) < 0.38:
            cmd.linear.x = min(cmd.linear.x, 0.14)

        self._publish_smooth_cmd(
            cmd.linear.x,
            cmd.angular.z,
        )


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
