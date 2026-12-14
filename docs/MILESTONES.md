# Technical Documentation & Milestone Report

## 1. System Design & Generic Approach

Rather than writing separate code paths for each of the 7 assessment cases, the robot's behavior is modeled by **one generic trip-level state machine** in [butler_fsm.py](../src/restaurant_butler/restaurant_butler/butler_fsm.py):

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> NAV_TO_KITCHEN: submit_orders()
    NAV_TO_KITCHEN --> WAIT_KITCHEN: arrive at kitchen
    NAV_TO_KITCHEN --> RETURN_HOME: cancel all
    WAIT_KITCHEN --> NAV_TO_TABLE: confirm_kitchen() or auto_dwell
    WAIT_KITCHEN --> RETURN_HOME: timeout or cancel all
    NAV_TO_TABLE --> WAIT_TABLE: arrive at table
    NAV_TO_TABLE --> NAV_TO_TABLE: cancel current -> next table
    NAV_TO_TABLE --> RETURN_TO_KITCHEN: cancel last -> food on board
    WAIT_TABLE --> NAV_TO_TABLE: confirm / timeout / cancel -> next table
    WAIT_TABLE --> RETURN_TO_KITCHEN: last table & undelivered_items > 0
    WAIT_TABLE --> RETURN_HOME: last table & undelivered_items == 0
    RETURN_TO_KITCHEN --> RETURN_HOME: arrive at kitchen
    RETURN_HOME --> IDLE: arrive at home
```

### Core Invariant (`undelivered_items`)
- When the kitchen confirms pickup (`food_collected = True`), all tables in `active_orders` are loaded onto the robot's trays.
- Confirming delivery at a table removes it cleanly without incrementing `undelivered_items`.
- Timing out at a table (`WAIT_TABLE`) or canceling a table after `food_collected == True` increments `undelivered_items`.
- When `active_orders` becomes empty, `_dispatch_next_table_or_return()` checks `undelivered_items > 0`:
  - If `0`: go directly to `RETURN_HOME`.
  - If `> 0`: go to `RETURN_TO_KITCHEN` first to drop off leftover food, then `RETURN_HOME`.

This single invariant satisfies Scenarios 1, 2, 3a, 3b, 4a, 4b, 5, 6, and 7 uniformly for any number of configured tables.

---

## 2. Navigation & Obstacle Avoidance

In [robot_controller.py](../src/restaurant_butler/restaurant_butler/robot_controller.py):
- `kitchen_position` was corrected from `(-2.7, 2.8)` (inside the `kitchen_counter` collider) to `(-2.8, 1.9)` directly in front of the counter.
- Replaced naive `front < 0.75` binary rotation (which oscillated when facing `obstacle_barrier` near home) with `_select_clear_heading()`:
  - Scans candidate relative headings `theta` in `[-pi, pi]` at 5° increments.
  - Checks a `±0.42 rad` safety cone around `theta` against `/scan` ranges.
  - Minimizes angular deviation from the goal direction plus a small directional hysteresis term (`last_steer_dir`) to commit cleanly around obstacles.

---

## 3. Milestone-by-Milestone Verification

| Milestone | Scenario | Key Action / Trigger | Expected Route |
| :--- | :--- | :--- | :--- |
| **M1** | Single order, no confirmation | `mode auto` + `order table1` | `home → kitchen → table1 → home` |
| **M2** | Single order with confirmation & timeout | `mode manual` + `order table1` (no confirm) | `home → kitchen → (timeout) → home` |
| **M3a** | Kitchen timeout | `order table1`, no `/butler/confirm_kitchen` | `home → kitchen → (timeout) → home` |
| **M3b** | Table timeout after kitchen pickup | `confirm kitchen`, no `confirm table` | `home → kitchen → table1 → (timeout) → kitchen → home` |
| **M4** | Single order cancellation | `cancel table1` before/after kitchen | Before: `→ home`; After: `→ kitchen → home` |
| **M5** | Multiple batched orders | `order table1 table2 table3` + all confirmations | `home → kitchen → table1 → table2 → table3 → home` |
| **M6** | Batch with table1 timeout | `confirm kitchen`, skip `table1` on timeout, confirm `table2`, `table3` | `home → kitchen → table1(skip) → table2 → table3 → kitchen → home` |
| **M7** | Batch with table2 canceled | `order table1 table2 table3`, `cancel table2` | `home → kitchen → table1 → table3 → kitchen → home` |
