"""Generic finite-state machine for the Restaurant Butler delivery workflow."""

from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Dict, Iterable, List, Optional, Tuple


@dataclass
class ButlerConfig:
    """Configuration for the butler finite-state machine."""

    home_position: Tuple[float, float] = (0.0, 0.0)
    kitchen_position: Tuple[float, float] = (-2.8, 1.9)
    table_positions: Dict[str, Tuple[float, float]] = field(
        default_factory=lambda: {
            'table1': (0.15, 2.3),
            'table2': (0.15, -0.2),
            'table3': (0.15, -2.7),
        }
    )
    require_kitchen_confirm: bool = True
    require_table_confirm: bool = True
    kitchen_timeout_sec: float = 20.0
    table_timeout_sec: float = 20.0
    auto_dwell_sec: float = 2.0


class ButlerFSM:
    """Unified state machine handling single, batched, timeout, and canceled orders."""

    def __init__(
        self,
        config: Optional[ButlerConfig] = None,
        status_callback: Optional[Callable[[str], None]] = None,
        kitchen_order_callback: Optional[Callable[[List[str]], None]] = None,
    ):
        self.config = config or ButlerConfig()
        self._on_status = status_callback or (lambda _msg: None)
        self._on_kitchen_order = kitchen_order_callback or (lambda _orders: None)

        self.state: str = 'IDLE'
        self.active_orders: List[str] = []
        self.next_trip_queue: deque = deque()
        self.current_table: Optional[str] = None
        self.food_collected: bool = False
        self.undelivered_items: int = 0

        self.goal: Tuple[float, float] = self.config.home_position
        self.wait_started_sec: Optional[float] = None

    @staticmethod
    def parse_tables(raw_text: str) -> List[str]:
        """Parse single, comma-separated, or space-separated table names."""
        normalized = raw_text.replace(',', ' ').strip().lower()
        return [tok for tok in normalized.split() if tok]

    def _emit_status(self, message: str) -> None:
        self._on_status(message)

    def _start_nav(self, destination: Tuple[float, float], state: str) -> None:
        self.goal = destination
        self.state = state
        self.wait_started_sec = None
        self._emit_status(
            f'{state}: destination ({destination[0]:.2f}, {destination[1]:.2f})'
        )

    def submit_orders(
        self, tables: Iterable[str], now_sec: float
    ) -> Tuple[List[str], List[str]]:
        """Accept one or more table orders into the current or next trip.

        Returns (accepted_tables, invalid_tables).
        """
        accepted: List[str] = []
        invalid: List[str] = []

        for raw in tables:
            table = raw.strip().lower()
            if table not in self.config.table_positions:
                invalid.append(raw)
                continue
            accepted.append(table)

        if not accepted:
            return accepted, invalid

        can_join_current = (
            self.state in ('IDLE', 'NAV_TO_KITCHEN', 'WAIT_KITCHEN')
            and not self.food_collected
        )

        if can_join_current:
            for table in accepted:
                if table not in self.active_orders:
                    self.active_orders.append(table)
            self._emit_status(f'Order accepted: {", ".join(accepted)}')
            if self.state == 'IDLE':
                self._begin_trip(now_sec)
            elif self.state == 'WAIT_KITCHEN':
                self._on_kitchen_order(list(self.active_orders))
        else:
            for table in accepted:
                if table not in self.next_trip_queue:
                    self.next_trip_queue.append(table)
            self._emit_status(
                f'Order queued for next trip: {", ".join(accepted)}'
            )

        return accepted, invalid

    def _begin_trip(self, _now_sec: float) -> None:
        if not self.active_orders:
            self.state = 'IDLE'
            return
        self.current_table = None
        self.food_collected = False
        self.undelivered_items = 0
        self._emit_status(
            f'Starting trip for {", ".join(self.active_orders)} -> kitchen'
        )
        self._start_nav(self.config.kitchen_position, 'NAV_TO_KITCHEN')

    def _dispatch_next_table_or_return(self) -> None:
        if self.active_orders:
            self.current_table = self.active_orders[0]
            dest = self.config.table_positions[self.current_table]
            self._emit_status(f'Delivering to {self.current_table}')
            self._start_nav(dest, 'NAV_TO_TABLE')
            return

        self.current_table = None
        if self.undelivered_items > 0:
            self._emit_status(
                'Unconfirmed/canceled food on board; returning to kitchen first'
            )
            self._start_nav(self.config.kitchen_position, 'RETURN_TO_KITCHEN')
        else:
            self._emit_status('All trip deliveries complete; returning home')
            self._start_nav(self.config.home_position, 'RETURN_HOME')

    def on_arrived_at_goal(self, now_sec: float) -> None:
        """Advance state machine when the robot reaches its current goal."""
        if self.state == 'NAV_TO_KITCHEN':
            self.state = 'WAIT_KITCHEN'
            self.wait_started_sec = now_sec
            self._on_kitchen_order(list(self.active_orders))
            if self.config.require_kitchen_confirm:
                self._emit_status(
                    f'Arrived at kitchen for {", ".join(self.active_orders)}. '
                    f'Waiting for kitchen confirmation '
                    f'({self.config.kitchen_timeout_sec:.0f}s timeout).'
                )
            else:
                self._emit_status(
                    f'Arrived at kitchen for {", ".join(self.active_orders)}. '
                    f'Auto-collecting food.'
                )
            return

        if self.state == 'NAV_TO_TABLE':
            self.state = 'WAIT_TABLE'
            self.wait_started_sec = now_sec
            if self.config.require_table_confirm:
                self._emit_status(
                    f'Arrived at {self.current_table}. Waiting for customer '
                    f'confirmation ({self.config.table_timeout_sec:.0f}s timeout).'
                )
            else:
                self._emit_status(
                    f'Arrived at {self.current_table}. Delivering order.'
                )
            return

        if self.state == 'RETURN_TO_KITCHEN':
            self._emit_status(
                'Returned uncollected/canceled food to kitchen. Going home.'
            )
            self.undelivered_items = 0
            self.food_collected = False
            self._start_nav(self.config.home_position, 'RETURN_HOME')
            return

        if self.state == 'RETURN_HOME':
            self.state = 'IDLE'
            self.current_table = None
            self.food_collected = False
            self.undelivered_items = 0
            self.wait_started_sec = None
            self._emit_status('Returned home. Ready for orders.')
            if self.next_trip_queue:
                next_batch = list(self.next_trip_queue)
                self.next_trip_queue.clear()
                self.submit_orders(next_batch, now_sec)

    def confirm_kitchen(self) -> Tuple[bool, str]:
        """Confirm food pickup at the kitchen."""
        if self.state != 'WAIT_KITCHEN':
            return False, f'Not waiting at kitchen (state={self.state})'
        if not self.active_orders:
            self._start_nav(self.config.home_position, 'RETURN_HOME')
            return False, 'No active orders remaining; returning home'

        self.food_collected = True
        self._emit_status(
            f'Food collected at kitchen for {", ".join(self.active_orders)}'
        )
        self._dispatch_next_table_or_return()
        return True, f'Kitchen confirmed for {", ".join(self.active_orders)}'

    def confirm_table(self, table_name: Optional[str] = None) -> Tuple[bool, str]:
        """Confirm delivery at the current customer table."""
        if self.state != 'WAIT_TABLE' or not self.current_table:
            return False, f'Not waiting at a table (state={self.state})'

        if table_name:
            requested = table_name.strip().lower()
            if requested not in ('confirm', 'yes', 'ok', 'received', self.current_table):
                return (
                    False,
                    f'Confirmation for {requested} ignored while at {self.current_table}',
                )

        delivered = self.current_table
        if delivered in self.active_orders:
            self.active_orders.remove(delivered)
        self._emit_status(f'Order delivered and confirmed at {delivered}')
        self._dispatch_next_table_or_return()
        return True, f'Delivered {delivered}'

    def request_return_home(self) -> Tuple[bool, str]:
        """Interrupt pending orders and safely send the robot home."""
        self.next_trip_queue.clear()

        carrying_food = self.food_collected and (
            self.active_orders or self.undelivered_items > 0
        )

        if carrying_food:
            self.undelivered_items += len(self.active_orders)
            self.active_orders.clear()
            self.current_table = None
            self._emit_status(
                'Manual home request: returning undelivered food to kitchen first'
            )
            self._start_nav(
                self.config.kitchen_position, 'RETURN_TO_KITCHEN'
            )
            return True, 'Returning to kitchen first, then home'

        self.active_orders.clear()
        self.current_table = None
        self.food_collected = False
        self.undelivered_items = 0
        self.wait_started_sec = None
        self._emit_status('Manual home request accepted')
        self._start_nav(self.config.home_position, 'RETURN_HOME')
        return True, 'Returning home'

    def cancel_orders(self, targets: Iterable[str]) -> Tuple[bool, str]:
        """Cancel specific tables or 'all' active/queued orders."""
        target_list = [t.strip().lower() for t in targets if t.strip()]
        if not target_list:
            return False, 'No cancellation target specified'

        cancel_all = 'all' in target_list
        if cancel_all:
            self.next_trip_queue.clear()
            target_set = set(self.active_orders)
        else:
            target_set = set(target_list)
            self.next_trip_queue = deque(
                t for t in self.next_trip_queue if t not in target_set
            )

        removed_active = [t for t in self.active_orders if t in target_set]
        if not removed_active:
            return (
                cancel_all,
                'Cleared queued orders' if cancel_all else 'Matching order not active',
            )

        for t in removed_active:
            self.active_orders.remove(t)

        if self.food_collected:
            self.undelivered_items += len(removed_active)

        self._emit_status(f'Canceled order(s): {", ".join(removed_active)}')

        if self.state in ('NAV_TO_KITCHEN', 'WAIT_KITCHEN'):
            if not self.active_orders:
                self._emit_status(
                    'All orders canceled before pickup; returning home'
                )
                self._start_nav(self.config.home_position, 'RETURN_HOME')
        elif self.state in ('NAV_TO_TABLE', 'WAIT_TABLE'):
            if self.current_table in removed_active:
                self._emit_status(
                    f'Skipping canceled current target {self.current_table}'
                )
                self._dispatch_next_table_or_return()

        return True, f'Canceled {", ".join(removed_active)}'

    def tick(self, now_sec: float) -> None:
        """Handle confirmation timeouts and auto-confirm dwell timers."""
        if self.wait_started_sec is None:
            return
        elapsed = now_sec - self.wait_started_sec

        if self.state == 'WAIT_KITCHEN':
            if not self.config.require_kitchen_confirm:
                if elapsed >= self.config.auto_dwell_sec:
                    self.confirm_kitchen()
                return
            if elapsed >= self.config.kitchen_timeout_sec:
                self._emit_status(
                    'Kitchen confirmation timeout; returning home'
                )
                self.active_orders.clear()
                self.food_collected = False
                self.undelivered_items = 0
                self._start_nav(self.config.home_position, 'RETURN_HOME')
            return

        if self.state == 'WAIT_TABLE':
            if not self.config.require_table_confirm:
                if elapsed >= self.config.auto_dwell_sec:
                    self.confirm_table()
                return
            if elapsed >= self.config.table_timeout_sec:
                timed_out = self.current_table
                if timed_out and timed_out in self.active_orders:
                    self.active_orders.remove(timed_out)
                self.undelivered_items += 1
                self._emit_status(
                    f'Table confirmation timeout at {timed_out}; moving on'
                )
                self._dispatch_next_table_or_return()

    def snapshot(self) -> Dict[str, object]:
        """Return a JSON-serializable state snapshot."""
        return {
            'state': self.state,
            'active_orders': list(self.active_orders),
            'current_table': self.current_table,
            'queued_orders': list(self.next_trip_queue),
            'food_collected': self.food_collected,
            'undelivered_items': self.undelivered_items,
            'goal': [round(self.goal[0], 2), round(self.goal[1], 2)],
            'require_kitchen_confirm': self.config.require_kitchen_confirm,
            'require_table_confirm': self.config.require_table_confirm,
        }
