# Café Butler Robot — ROS 2 Humble + Nav2

An autonomous butler for the French Door Café. The host places orders by table number; the robot collects the food from the kitchen, delivers it to the tables and returns home. It handles confirmations with timeouts, cancellations at any point, and multiple orders in one trip.

**All 7 required test cases pass in Gazebo** — see [`cafe_butler/logs/test_results.txt`](cafe_butler/logs/test_results.txt).

Demo video: https://youtu.be/8mpx62VF7x4

---

## 1. Quick start

Tested on Ubuntu 22.04, ROS 2 Humble, Gazebo Classic 11, TurtleBot3 (burger).

```bash
# dependencies
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-slam-toolbox \
                 ros-humble-turtlebot3* ros-humble-gazebo-ros-pkgs

# build
mkdir -p ~/cafe_ws/src && cd ~/cafe_ws/src
git clone https://github.com/MithillPrabhu/cafe_butler_robot_GR.git .
cd ~/cafe_ws && colcon build --symlink-install && source install/setup.bash

# run the whole demo (Gazebo + Nav2 + RViz + butler) with one command
ros2 launch cafe_butler cafe_butler.launch.py

# in a second terminal, run all 7 test cases automatically
ros2 run cafe_butler run_tests
```

## 2. Packages

| Package | Type | Contents |
| --- | --- | --- |
| `butler_interfaces` | ament_cmake | Custom services and message for the butler |
| `cafe_butler` | ament_python | Café world, map, Nav2 parameters, butler node, test runner, launch files |

```
cafe_butler/
├── cafe_butler/
│   ├── butler_node.py        # order handling state machine (Nav2 action client)
│   └── test_scenarios.py     # automatic runner for the 7 test cases
├── config/
│   ├── cafe.yaml             # locations + butler behaviour (no positions in code)
│   └── nav2_params.yaml      # Nav2 parameters, adapted for Humble
├── launch/
│   ├── cafe_world.launch.py  # Gazebo café + TurtleBot3
│   └── cafe_butler.launch.py # world + Nav2 + RViz + butler node
├── maps/cafe.pgm, cafe.yaml  # map built with slam_toolbox
├── worlds/cafe.world         # SDF café: walls, kitchen counter, 3 tables
└── logs/                     # recorded test runs
```

## 3. Architecture

```mermaid
flowchart LR
    Host["Host / kitchen / table<br/>(terminal or run_tests)"] -- "/butler/place_order<br/>/butler/cancel_order<br/>/butler/confirm" --> Butler["butler_node<br/>(state machine)"]
    Butler -- "/butler/status" --> Host
    Butler -- "navigate_to_pose (action)" --> Nav2["Nav2<br/>planner · controller · BT"]
    Butler -- "/initialpose" --> AMCL
    Nav2 -- "/cmd_vel" --> Gazebo["Gazebo café<br/>TurtleBot3"]
    Gazebo -- "/scan, /odom, TF" --> Nav2
    Gazebo -- "/scan, TF" --> AMCL
    MapServer["map_server<br/>maps/cafe.yaml"] -- "/map" --> AMCL
    MapServer -- "/map" --> Nav2
```

### ROS 2 concepts used

| Concept | Where |
| --- | --- |
| Custom services | `PlaceOrder`, `CancelOrder`, `Confirm` (`butler_interfaces/srv`) |
| Custom message + topic | `ButlerStatus` on `/butler/status` (2 Hz) |
| Action client | `nav2_msgs/action/NavigateToPose`, with goal cancellation |
| Parameters | locations, timeout, confirmation on/off, route optimisation — all in YAML, changeable at runtime with `ros2 param set` |
| Launch files | one command starts Gazebo, Nav2, RViz and the butler; `TimerAction` orders the start-up |
| Executors and callback groups | `MultiThreadedExecutor` + `ReentrantCallbackGroup`, so services are answered while the robot is driving |
| TF / localization | AMCL on a slam_toolbox map; the node publishes `/initialpose` until `/amcl_pose` confirms localization |
| Lifecycle nodes | Nav2 servers managed by `lifecycle_manager` |
| Simulation | Gazebo Classic world in SDF, TurtleBot3 diff-drive and lidar plugins |

## 4. Interfaces

```bash
# place an order (one or several tables)
ros2 service call /butler/place_order butler_interfaces/srv/PlaceOrder "{tables: [1, 2, 3]}"
# cancel one table (0 = cancel everything)
ros2 service call /butler/cancel_order butler_interfaces/srv/CancelOrder "{table: 2}"
# confirm at a location: kitchen, table1, table2, ...
ros2 service call /butler/confirm butler_interfaces/srv/Confirm "{location: 'kitchen'}"
# watch the robot
ros2 topic echo /butler/status
```

`ButlerStatus`: `state`, `current_target`, `pending_tables`, `onboard_tables`, `delivered_tables`, `undelivered_tables`.

## 5. How the butler decides

One mission handles every order received before the robot reaches the kitchen. Orders that arrive later are queued for the next mission.

```mermaid
flowchart TD
    Idle["IDLE at home"] -->|order received| ToKitchen["Go to kitchen"]
    ToKitchen -->|all orders cancelled| Home
    ToKitchen --> WaitK["Wait for kitchen confirmation"]
    WaitK -->|timeout| Home["Go home"]
    WaitK -->|confirmed: food on board| Next["Next table<br/>(nearest first)"]
    Next -->|table cancelled| Skip["Mark undelivered"]
    Next --> WaitT["Wait for table confirmation"]
    WaitT -->|confirmed| Delivered["Mark delivered"]
    WaitT -->|timeout| Skip
    Delivered --> More{"More tables?"}
    Skip --> More
    More -->|yes| Next
    More -->|"no, food left"| Return["Return food to kitchen"] --> Home
    More -->|"no, all delivered"| Home
    Home --> Idle
```

Rules that cover all 7 test cases:

1. Every trip starts at the kitchen; no confirmation there within the timeout means **go home** (nothing was collected).
2. Each table is visited in turn. A table that is cancelled (before or during the trip to it) or does not confirm in time is **skipped**.
3. If any collected food was not delivered, the robot **returns to the kitchen before going home**; otherwise it goes straight home.
4. Cancelling the only order while driving to the kitchen **aborts the trip and returns home**.

With `require_confirmation: false` the robot only pauses at each stop (test case 1).

### Generic, not hard-coded
- Locations live in `config/cafe.yaml`. Adding `table4` is one line in `location_names` and one pose; the code finds tables by name.
- Any number of tables per order, any order of arrival, orders queued while busy.
- `optimize_route: true` visits tables nearest-first from the kitchen.

## 6. Test cases

Run all with `ros2 run cafe_butler run_tests`, or some with `ros2 run cafe_butler run_tests 4a 7`. The runner plays host, kitchen and customers by reacting to `/butler/status`, then checks what was delivered and returned.

| # | Scenario | Path | Result |
| --- | --- | --- | --- |
| 1 | Single order, no confirmation | home → kitchen → table1 → home | PASS |
| 2 | Nobody attends, timeout | home → kitchen → (timeout) → home | PASS |
| 3a | No confirmation at kitchen | home → kitchen → (timeout) → home | PASS |
| 3b | Food collected, no confirmation at table | kitchen → table3 → (timeout) → kitchen → home | PASS |
| 4a | Cancelled while going to the table | kitchen → (cancel) → kitchen → home | PASS |
| 4b | Cancelled while going to the kitchen | (cancel) → home | PASS |
| 5 | Three tables, all confirm | kitchen → table1 → table2 → table3 → home | PASS |
| 6 | Three tables, table1 does not confirm | kitchen → table1 (timeout) → table2 → table3 → kitchen → home | PASS |
| 7 | Three tables, table2 cancelled | kitchen → table1 → table3 → kitchen → home | PASS |

## 7. Milestones

| Milestone | What was done |
| --- | --- |
| 0 | Workspace, SDF café world, TurtleBot3 spawn launch |
| 1 | Map with slam_toolbox, Nav2 + AMCL on the café map |
| 2 | Custom interfaces, butler node, single-order delivery (test 1) |
| 3 | Confirmations with timeout at kitchen and table (tests 2, 3) |
| 4 | Cancellation through Nav2 goal cancel (test 4) |
| 5 | Multi-table delivery, skip and return-to-kitchen rules (tests 5–7) |
| 6 | Automatic test runner, logs, documentation |

## 8. Problems found and fixed

| Symptom | Cause | Fix |
| --- | --- | --- |
| `colcon build` failed: `canonicalize_version() got an unexpected keyword argument` | User-installed setuptools newer than the system `packaging` | `pip3 install --user setuptools==58.2.0` |
| `KeyError: 'TURTLEBOT3_MODEL'` | Environment variable not set | Set inside the launch file |
| Gazebo window black, gzserver exit code 255 | Old gzserver still running | `pkill -9 gzserver` before launch |
| Navigation stayed inactive: `Failed to create global planner` | TurtleBot3 params use the newer plugin name `nav2_navfn_planner::NavfnPlanner`; Humble expects `nav2_navfn_planner/NavfnPlanner` | Own `nav2_params.yaml` with Humble names (planner and behaviors) |
| Goals failed: `Transform data too old`, AMCL rejected the initial pose | Params file had no `use_sim_time`, so Nav2 ran on wall time while Gazebo ran on sim time | `use_sim_time: True` under every node |
| Robot not localized at start | Initial pose sent before AMCL was ready | Node publishes `/initialpose` until `/amcl_pose` arrives; AMCL `set_initial_pose` |
| One Nav2 crash took down every server | All servers in one composed process | `use_composition: False` |

## 9. Parameters (`config/cafe.yaml`)

| Parameter | Default | Meaning |
| --- | --- | --- |
| `confirmation_timeout` | 15.0 s | Wait at kitchen or table before giving up |
| `require_confirmation` | true | false = test case 1 behaviour |
| `stop_time` | 2.0 s | Pause at a stop when no confirmation is needed |
| `optimize_route` | true | Nearest-table-first delivery order |
| `location_names` | home, kitchen, table1–3 | Named poses `[x, y, yaw]` in the map frame |

## 10. Possible improvements
- Kitchen and table confirmation through a small GUI or physical buttons instead of service calls.
- Re-order the route by distance after each skip, and allow new orders to join a trip already on its way to the tables.
- Battery-aware returns and a docking station at home.
- Keep-out zones around the kitchen with Nav2 costmap filters.
