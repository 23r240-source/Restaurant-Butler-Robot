# The French Door Café — Autonomous Restaurant Butler (ROS 2 Humble)

Autonomous café butler delivery system built with **ROS 2 Humble** and **Ignition Gazebo**, designed for **The French Door Café** (`table1`, `table2`, `table3`, plus arbitrary parameter-defined tables).

---

## Key Capabilities & Architecture

- **Generic Finite-State Machine ([butler_fsm.py](src/restaurant_butler/restaurant_butler/butler_fsm.py))**:
  A single parameterized state machine (`IDLE`, `NAV_TO_KITCHEN`, `WAIT_KITCHEN`, `NAV_TO_TABLE`, `WAIT_TABLE`, `RETURN_TO_KITCHEN`, `RETURN_HOME`) handles all 7 operational scenarios without hardcoded per-scenario branches:
  1. Single order with zero confirmation (auto-confirm mode).
  2. Single order with confirmation & configurable timeouts.
  3. Kitchen timeout → home directly vs. table timeout after pickup → return food to kitchen → home.
  4. Mid-task cancellation (before pickup → home; after pickup → kitchen → home).
  5. Batched multi-table delivery in one kitchen trip (`table1 → table2 → table3 → home`).
  6. Multi-table delivery with an unconfirmed table timeout → skip to remaining tables → return leftover food to kitchen → home.
  7. Multi-table delivery with individual table cancellation → skip canceled table → deliver remaining tables → return leftover food to kitchen → home.
- **360° LiDAR Gap-Selection Navigation ([robot_controller.py](src/restaurant_butler/restaurant_butler/robot_controller.py))**:
  Evaluates collision-free headings across the full 360° `/scan` cone with hysteresis (`last_steer_dir`) and latched close-obstacle recovery so the robot navigates cleanly around café planters, stanchions, and counters without oscillation.
- **ROS 2 Concepts Used**:
  - **Topics**: `/order_request`, `/order_cancel`, `/kitchen_confirm`, `/kitchen_ready`, `/table_confirm`, `/kitchen_order`, `/order_status`, `/butler_state`, `/cmd_vel`, `/odom`, `/scan`.
  - **Services (`std_srvs`)**: `/butler/confirm_kitchen`, `/butler/confirm_table`, `/butler/cancel_all`, `/butler/set_auto_confirm`.
  - **Parameters (`butler_params.yaml`)**: Dynamic confirmation toggles, timeouts, speeds, and arbitrary table coordinates.
  - **TF2 & URDF/Xacro**: Publishes `odom → base_footprint` transforms alongside `robot_state_publisher` and `ros_gz_bridge`.
- **Upgraded Aesthetics**:
  - **Butler Robot ([restaurant_butler_ignition.urdf.xacro](src/restaurant_butler_description/urdf/restaurant_butler_ignition.urdf.xacro))**: Rounded midnight-slate chassis, champagne-gold trim, cyan LED visor, dual walnut/gold serving trays with espresso cup and serving cloche.
  - **French Door Café World ([restaurant_ignition.sdf](src/restaurant_butler_description/worlds/restaurant_ignition.sdf))**: French glass double-door entrance, hardwood floor & dining rug, labeled floor docking/service pads, espresso bar counter, dressed bistro tables, café planters, and warm interior lighting.

---

## Workspace Structure

```text
restaurant_butler_ws/
├── README.md
├── docs/
│   └── MILESTONES.md
└── src/
    ├── restaurant_butler/
    │   ├── config/butler_params.yaml
    │   ├── launch/butler_system.launch.py
    │   ├── restaurant_butler/
    │   │   ├── butler_fsm.py
    │   │   ├── robot_controller.py
    │   │   ├── butler_cli.py
    │   │   ├── kitchen_manager.py
    │   │   └── order_manager.py
    │   └── test/test_butler_fsm.py
    └── restaurant_butler_description/
        ├── launch/ignition.launch.py
        ├── urdf/restaurant_butler_ignition.urdf.xacro
        └── worlds/restaurant_ignition.sdf
```

---

## Build & Test

```bash
cd /home/sedhu/restaurant_butler_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

# Run unit tests (covers all 7 scenarios)
pytest src/restaurant_butler/test/test_butler_fsm.py -v
```

---

## Running the Robot & Performing Terminal Operations

### 1. Launch the Simulation & Controller
```bash
source /opt/ros/humble/setup.bash
source /home/sedhu/restaurant_butler_ws/install/setup.bash

# Manual confirmation + timeout mode (supports Scenarios 2-7):
ros2 launch restaurant_butler butler_system.launch.py

# OR zero-confirmation mode (Scenario 1) with optional auto-kitchen:
ros2 launch restaurant_butler butler_system.launch.py require_kitchen_confirm:=false require_table_confirm:=false
```

### 2. Operate from Terminal (`butler_cli`)
Open a sourced terminal and run **one-line commands** or start the **interactive console** (`ros2 run restaurant_butler butler_cli`):

```bash
# Scenario 1: Auto-confirm mode + single order
ros2 run restaurant_butler butler_cli mode auto
ros2 run restaurant_butler butler_cli order table1

# Scenarios 2-4: Manual confirmation + timeout / cancellation mode
ros2 run restaurant_butler butler_cli mode manual
ros2 run restaurant_butler butler_cli order table1
ros2 run restaurant_butler butler_cli confirm kitchen   # when at kitchen
ros2 run restaurant_butler butler_cli confirm table     # when at table
ros2 run restaurant_butler butler_cli cancel table1     # cancel active order

# Scenarios 5-7: Multiple batched orders
ros2 run restaurant_butler butler_cli order table1 table2 table3
ros2 run restaurant_butler butler_cli confirm kitchen
ros2 run restaurant_butler butler_cli cancel table2     # skip table2 mid-trip
ros2 run restaurant_butler butler_cli confirm table     # confirm table1, then table3

# Check live state JSON
ros2 run restaurant_butler butler_cli status
```

### Direct ROS 2 Topic / Service Equivalents
```bash
ros2 topic pub --once /order_request std_msgs/msg/String "{data: 'table1,table2,table3'}"
ros2 service call /butler/confirm_kitchen std_srvs/srv/Trigger "{}"
ros2 service call /butler/confirm_table std_srvs/srv/Trigger "{}"
ros2 topic pub --once /order_cancel std_msgs/msg/String "{data: 'table2'}"
ros2 topic echo /order_status
```
