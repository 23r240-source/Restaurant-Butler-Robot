"""Ergonomic ROS 2 CLI and interactive console for the Restaurant Butler."""

import json
import sys
import threading
import time
from typing import List

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


HELP_TEXT = """
French Door Cafe Butler CLI Commands:
  order <t1> [t2 ...]   Send single or batched orders (e.g. order table1 table2 table3)
  confirm kitchen | ck  Confirm food pickup at the kitchen
  confirm table   | ct  Confirm delivery at the current customer table
  cancel <t1|all>       Cancel a specific table or 'all' orders
  mode auto             Enable Scenario 1 zero-confirmation mode
  mode manual           Enable Scenarios 2-7 confirmation + timeout mode
  return home           Interrupt orders and send the robot home
  status                Show current robot state and position
  help                  Show this command list
  quit / exit           Exit interactive CLI
""".strip()


class ButlerCLI(Node):
    """ROS 2 client node providing one-shot and interactive control."""

    def __init__(self):
        super().__init__('butler_cli')
        self.order_pub = self.create_publisher(String, '/order_request', 10)
        self.cancel_pub = self.create_publisher(String, '/order_cancel', 10)

        self.cli_kitchen = self.create_client(Trigger, '/butler/confirm_kitchen')
        self.cli_table = self.create_client(Trigger, '/butler/confirm_table')
        self.cli_cancel_all = self.create_client(Trigger, '/butler/cancel_all')
        self.cli_return_home = self.create_client(Trigger, '/butler/return_home')
        self.cli_auto = self.create_client(SetBool, '/butler/set_auto_confirm')

        self.latest_state = None
        self.create_subscription(String, '/butler_state', self._on_state, 10)
        self.create_subscription(String, '/order_status', self._on_status, 10)
        self.print_live_status = False

    def _on_state(self, msg: String) -> None:
        try:
            self.latest_state = json.loads(msg.data)
        except json.JSONDecodeError:
            pass

    def _on_status(self, msg: String) -> None:
        if self.print_live_status:
            print(f'\n[STATUS] {msg.data}')

    def _wait_for_sub(self, pub, timeout: float = 3.0) -> None:
        deadline = time.time() + timeout
        while time.time() < deadline and pub.get_subscription_count() == 0:
            time.sleep(0.05)

    def _call_service(self, client, req, timeout: float = 3.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return False, f'Service {client.srv_name} unavailable'
        future = client.call_async(req)
        deadline = time.time() + timeout
        while time.time() < deadline and not future.done():
            time.sleep(0.02)
        if not future.done() or future.result() is None:
            return False, f'Service {client.srv_name} timed out'
        res = future.result()
        return res.success, res.message

    def execute_tokens(self, tokens: List[str]) -> bool:
        """Execute a parsed CLI command. Returns False to exit REPL."""
        if not tokens:
            return True

        cmd = tokens[0].lower()
        args = [t.lower().replace('table_', 'table') for t in tokens[1:]]

        if cmd in ('quit', 'exit', 'q'):
            return False

        if cmd in ('help', 'h', '?'):
            print(HELP_TEXT)
            return True

        if cmd in ('order', 'submit_order'):
            if not args:
                print('Usage: order <table1> [table2 ...]')
                return True
            self._wait_for_sub(self.order_pub)
            msg = String()
            msg.data = ','.join(args)
            self.order_pub.publish(msg)
            print(f'Sent order request: {msg.data}')
            return True

        if cmd in ('ck', 'confirm_kitchen'):
            args = ['kitchen']
            cmd = 'confirm'
        elif cmd in ('ct', 'confirm_delivery'):
            args = ['table']
            cmd = 'confirm'

        if cmd == 'confirm':
            if not args or args[0] not in ('kitchen', 'table'):
                print('Usage: confirm <kitchen|table>')
                return True
            client = self.cli_kitchen if args[0] == 'kitchen' else self.cli_table
            ok, detail = self._call_service(client, Trigger.Request())
            print(f'[{"OK" if ok else "INFO"}] {detail}')
            return True

        if cmd in ('cancel', 'cancel_order'):
            if not args:
                print('Usage: cancel <table_name|all>')
                return True
            if args[0] == 'all':
                ok, detail = self._call_service(
                    self.cli_cancel_all, Trigger.Request()
                )
                print(f'[{"OK" if ok else "INFO"}] {detail}')
                return True
            self._wait_for_sub(self.cancel_pub)
            msg = String()
            msg.data = ','.join(args)
            self.cancel_pub.publish(msg)
            print(f'Sent cancellation for: {msg.data}')
            return True

        if cmd in ('return', 'home'):
            if cmd == 'return' and args and args[0] != 'home':
                print('Usage: return home')
                return True
            ok, detail = self._call_service(
                self.cli_return_home, Trigger.Request()
            )
            print(f'[{"OK" if ok else "INFO"}] {detail}')
            return True

        if cmd == 'mode':
            if not args or args[0] not in ('auto', 'manual'):
                print('Usage: mode <auto|manual>')
                return True
            req = SetBool.Request()
            req.data = args[0] == 'auto'
            ok, detail = self._call_service(self.cli_auto, req)
            print(f'[{"OK" if ok else "INFO"}] {detail}')
            return True

        if cmd in ('status', 'robot_status'):
            deadline = time.time() + 1.5
            while time.time() < deadline and self.latest_state is None:
                time.sleep(0.05)
            if self.latest_state is None:
                print('No /butler_state received yet (is robot_controller running?)')
            else:
                print(json.dumps(self.latest_state, indent=2))
            return True

        print(f'Unknown command "{cmd}". Type "help" for commands.')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = ButlerCLI()
    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def _spin_worker():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    spin_thread = threading.Thread(target=_spin_worker, daemon=True)
    spin_thread.start()

    cli_args = [a for a in sys.argv[1:] if not a.startswith('--')]

    try:
        if cli_args:
            node.execute_tokens(cli_args)
            time.sleep(0.25)
        else:
            node.print_live_status = True
            print(HELP_TEXT)
            while True:
                try:
                    line = input('\nbutler> ').strip()
                except EOFError:
                    break
                if not node.execute_tokens(line.split()):
                    break
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()


if __name__ == '__main__':
    main()
