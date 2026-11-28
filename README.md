# Frontier Explorer for TurtleBot 4

Autonomous frontier-based exploration for TurtleBot 4 (ROS 2, Nav2, slam_toolbox).
The robot picks the reachable frontier with the best gain/distance score (3:2), drives there, stops early when the
frontier around a visible goal is already explored, returns to the start pose when
nothing is left, and saves the final map as a PNG.

## How it works

1. **Detect:** frontier detection on `/map` (`wave_front.py`); path costs avoid cells where the global costmap says the robot would touch an obstacle.
2. **Score:** each candidate gets `0.6 * gain/max - 0.4 * cost/max`, where gain = unknown area within 2.5 m of the goal and cost = path length.
3. **Check and navigate:** candidates are checked with the Nav2 planner (`compute_path_to_pose`) best score first; the first one with a path is sent to `navigate_to_pose`.
4. **Visibility:** each `/scan` checks whether the goal is inside the FOV window and not blocked by an obstacle (LiDAR line of sight).
5. **Goal check:** on every `/map` update, while the goal is visible, frontier cells around it are counted. If none are left, the goal is cancelled and a new frontier is selected.
6. **Finish:** no frontiers left -> map PNG is saved -> robot returns to its start pose.

## Requirements

- ROS 2 Jazzy (Gazebo Harmonic) or Humble (Ignition Fortress)
- TurtleBot 4 simulator, navigation and desktop packages, Pillow

```bash
sudo apt update
sudo apt install ros-$ROS_DISTRO-turtlebot4-simulator \
                 ros-$ROS_DISTRO-turtlebot4-navigation \
                 ros-$ROS_DISTRO-turtlebot4-desktop \
                 python3-pil
```

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select frontier_explorer --symlink-install
source install/setup.bash
```

## Run in simulation (everything on the PC)

**Terminal 1** - Gazebo + SLAM + Nav2 + RViz (simulator logs go to a file, `sim_logs:=screen` shows them):

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch frontier_explorer sim.launch.py                    # maze world
ros2 launch frontier_explorer sim.launch.py world:=warehouse   # or another world
```

**Terminal 2** - explorer. Start it any time: it waits for Nav2 by itself.
Press `D` to undock and start (keys: SPACE pause, W/S speed, M map snapshot, R reset).

```bash
source ~/ros2_ws/install/setup.bash
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true
# detailed logs:
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true \
  --log-level frontier_explorer_node:=debug
```

## Run on the real TurtleBot 4

Split: the robot (Raspberry Pi) runs its bringup and SLAM; the PC runs Nav2, RViz and the explorer.
Nav2's MPPI controller is too heavy for the Pi: there it falls behind, turns in place and aborts.
SLAM is light enough for the Pi and keeps `/map` and the `map -> odom` transform close to the LiDAR.

```
 TurtleBot 4 (RPi)                         PC
 ─────────────────                         ──────────────────────────────
 turtlebot4 bringup (base, LiDAR, /dock)   Nav2 (planner, MPPI, costmaps)
 slam_toolbox  -> /map, map->odom   =>     explorer_node
                                     <=    /cmd_vel
                                           RViz
```

**Before the first run**

- Robot and PC on the same network, with the same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`.
- If the robot uses the discovery server (TB4 setup), the PC must use it too
  (`source /etc/turtlebot4_discovery/setup.bash`, or set `ROS_DISCOVERY_SERVER` and
  `ROS_SUPER_CLIENT=True` as the TB4 user guide shows). Check with `ros2 topic list`: you must see `/scan`.
- Sync the clocks (`chrony`/NTP) on both machines. Nav2 on the PC uses the robot's TF time stamps;
  a skew of a few tenths of a second gives "extrapolation into the future" errors.

**Robot** (ssh into the Pi; the bringup service already runs the base and LiDAR):

```bash
ssh ubuntu@<robot-ip>
ros2 launch turtlebot4_navigation slam.launch.py
```

**PC, terminal 1** - Nav2 + RViz (no sim time):

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch frontier_explorer robot.launch.py
```

**PC, terminal 2** - explorer (waits for Nav2; press `D` to undock and start):

```bash
source ~/ros2_ws/install/setup.bash
ros2 run frontier_explorer explorer_node
```

If `/map` lags or the Pi is overloaded, stop SLAM on the robot and run it on the PC instead:
`ros2 launch frontier_explorer robot.launch.py slam:=true` (then the robot only runs its bringup).

## Sandbox (no ROS needed)

`frontier_alg_research/` is a pygame tool for trying the selection logic offline. It imports the
node's `wave_front.py`, so it always shows the current algorithm. It opens with the TB4 maze world,
half explored; paint free / occupied / unknown cells or move the robot, and the choice updates live.

```bash
cd frontier_alg_research && uv run main.py
```

<img src="docs/sandbox.png" alt="Sandbox on the maze world" width="640">

Cyan = reachable frontiers, pink = too close to a wall for the robot, numbers = rank by score.
Magenta ring = chosen goal (thin circle: 2.5 m gain area), green ring = what nearest-first would pick,
green/red circle = the 1 m goal check. Keys: `[` `]` gain weight, `C` costmap, `P` pin goal, `1-5` brush.
More in `frontier_alg_research/README.md`.

## Output

The final map is saved to `./frontier_maps/explored_map_<timestamp>.png`, and `M` saves a
`snapshot_<timestamp>.png` at any time (grey = unknown, white = free, black = occupied,
blue = driven path, green = start, red = robot, cyan = frontiers, yellow = candidate goals,
magenta = current goal, magenta cross = failed goal).

<img src="docs/explored_map_example.png" alt="Snapshot of a warehouse run" width="360">

*A snapshot (`M`) from a run in the warehouse world.*

## Settings

ROS parameter (set at launch with `-p`, or at runtime with `ros2 param set /frontier_explorer_node <name> <value>`):

| Parameter | Default | Meaning |
|---|---|---|
| `visibility_fov_deg` | 180.0 | FOV window around the heading for the goal-visibility check (1-360, 360 = no limit) |

Class constants in `explorer_node.py`:

| Constant | Default | Meaning |
|---|---|---|
| `DEFAULT_VEL_X` | 0.30 m/s | start speed (W/S keys change it, capped at `HARDWARE_SPEED_LIMIT` 0.306 m/s) |
| `XY_GOAL_TOL` / `YAW_GOAL_TOL` | 0.50 m / pi | Nav2 goal tolerances pushed to `controller_server` |
| `MAX_REPEAT_GOALS` | 2 | a frontier reached this many times but still open is blacklisted |
| `BLACKLIST_RADIUS` | 0.30 m | frontiers this close to a failed goal are skipped |
| `VISIBILITY_TOLERANCE` | 0.15 m | a return this close before the goal still counts as the goal |
| `VISIBILITY_WIDTH` | 0.10 m | half-width of the beam corridor checked around the goal |
| `VISIBILITY_CONFIRM_SCANS` | 3 | consecutive scans that must agree before the state flips |
| `FRONTIER_CHECK_RADIUS` | 1.0 m | area around the goal searched for frontiers |
| `FRONTIER_CHECK_INTERVAL` | 2.0 s | minimum time between two goal-check confirmations |
| `GAIN_WEIGHT` | 0.6 | score weight of gain vs distance (0.6 = 3:2, 0 = nearest first) |
| `GAIN_RADIUS` | 2.5 m | radius around a goal in which unknown area counts as gain |
| `FRONTIER_CHECK_MIN_CELLS` | 10 | smallest frontier group that counts (also the detector's minimum size) |
| `FRONTIER_CHECK_CONFIRMATIONS` | 4 | consecutive map updates without frontiers before cancelling |
| `USE_COSTMAP` | True | block cells where `/global_costmap/costmap` is ≥ `COSTMAP_BLOCKED_COST` (99 = robot body touches an obstacle) |
| `COSTMAP_MAX_AGE` | 5.0 s | older costmap is ignored (search on `/map` only) |
| `START_CLEARANCE` | 0.25 m | disk around the robot that is never blocked |
| `PATH_CHECK_MAX` | 10 | candidates checked with the Nav2 planner (`compute_path_to_pose`) per round, best score first |
| `PATH_CHECK_TIMEOUT` | 10.0 s | planner silent this long -> select again |
| `PATH_CHECK_MAX_ROUNDS` | 3 | rounds in a row without any path -> exploration complete |
| `MAP_IMAGE_DIR` | `./frontier_maps` | output folder of the PNG |

## Notes

- Hard-coded names: topics `/map`, `/scan`, action `navigate_to_pose`, frames `map` and `base_link`.
  For a namespaced robot remap them, e.g. `-r /map:=/robot1/map -r /scan:=/robot1/scan`.
- The goal check runs once per `/map` message, so its rate follows the map publish rate (`ros2 topic hz /map`).


## Layout

```
frontier_explorer/
├── explorer_node.py   # exploration node, visibility and goal check
├── wave_front.py      # occupancy grid helpers, frontier detection and scoring
├── markers.py         # RViz MarkerArray (/explorer/markers)
└── map_image.py       # PNG export
launch/
├── sim.launch.py      # Gazebo + SLAM + Nav2 + RViz
├── robot.launch.py    # real robot, PC side: Nav2 + RViz (slam:=true adds SLAM)
└── sim_stack.launch.py
```

See the sandbox section above for `frontier_alg_research/`.