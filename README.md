# Frontier Explorer for TurtleBot 4

Autonomous frontier-based exploration for TurtleBot 4 (ROS 2, Nav2, slam_toolbox).
The robot picks the closest reachable frontier, drives there, stops early when the
frontier around a visible goal is already explored, returns to the start pose when
nothing is left, and saves the final map as a PNG.

## How it works

1. **Detect:** frontier detection on `/map` (`wave_front.py`); path costs avoid cells where the global costmap says the robot would touch an obstacle.
2. **Check and navigate:** candidates are checked with the Nav2 planner (`compute_path_to_pose`) closest first; the first one with a path is sent to `navigate_to_pose`.
3. **Visibility:** each `/scan` checks whether the goal is inside the FOV window and not blocked by an obstacle (LiDAR line of sight).
4. **Goal check:** on every `/map` update, while the goal is visible, frontier cells around it are counted. If none are left, the goal is cancelled and a new frontier is selected.
5. **Finish:** no frontiers left -> map PNG is saved -> robot returns to its start pose.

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

## Run in simulation
### Option 1
```bash
    ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py   slam:=true nav2:=true rviz:=false world:=maze


    Undock the robot 

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p use_sim_time:=true 

rviz2 -d ~/Desktop/Kurs_dokumentacija/turtlebot4_frontier_ws/gazibo_env/turtlebot4_slam_nav.rviz --ros-args -p use_sim_time:=true

```

### Option 2

**Terminal 1** - simulator with SLAM, Nav2 and RViz (press *Play* in Gazebo if it starts paused):


```bash
# Jazzy
ros2 launch turtlebot4_gz_bringup turtlebot4_gz.launch.py   slam:=true nav2:=true rviz:=false world:=maze

# Humble
ros2 launch turtlebot4_ignition_bringup turtlebot4_ignition.launch.py slam:=true nav2:=true rviz:=true
```

**Terminal 2** - explorer (start it once Nav2 is up):

```bash
source ~/ros2_ws/install/setup.bash
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true
```

Detailed visibility / goal-check logs:

```bash
ros2 run frontier_explorer explorer_node --ros-args -p use_sim_time:=true \
  --log-level frontier_explorer_node:=debug
```

## Run on the real robot

```bash
# undock first
ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"

# SLAM and Nav2
ros2 launch turtlebot4_navigation slam.launch.py
ros2 launch turtlebot4_navigation nav2.launch.py

# RViz on the PC
ros2 launch turtlebot4_viz view_navigation.launch.py

# explorer (no use_sim_time)
ros2 run frontier_explorer explorer_node
```

Use the same `ROS_DOMAIN_ID` and RMW on the robot and the PC.

## Output

The final map is saved to `./frontier_maps/explored_map_<timestamp>.png`
(grey = unknown, white = free, black = occupied, blue = driven path,
green = start, red = robot, magenta cross = failed goal).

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
| `FRONTIER_CHECK_RADIUS` | 0.50 m | area around the goal searched for frontiers |
| `FRONTIER_CHECK_MIN_CELLS` | 10 | smallest frontier group that counts (also the detector's minimum size) |
| `FRONTIER_CHECK_CONFIRMATIONS` | 4 | consecutive map updates without frontiers before cancelling |
| `USE_COSTMAP` | True | block cells where `/global_costmap/costmap` is ≥ `COSTMAP_BLOCKED_COST` (99 = robot body touches an obstacle) |
| `COSTMAP_MAX_AGE` | 5.0 s | older costmap is ignored (search on `/map` only) |
| `START_CLEARANCE` | 0.25 m | disk around the robot that is never blocked |
| `PATH_CHECK_MAX` | 10 | candidates checked with the Nav2 planner (`compute_path_to_pose`) per round, closest first |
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
├── wave_front.py      # occupancy grid helpers, frontier detection
└── map_image.py       # PNG export
```