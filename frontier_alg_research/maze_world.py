"""
The TurtleBot 4 'maze' Gazebo world as an occupancy grid, half explored.

Walls are the boxes from turtlebot4_gz_bringup/worlds/maze.sdf (20 x 20 m, robot spawns at 0, 0).
`demo_grid()` simulates what slam_toolbox has mapped after a short drive: a 360 deg LiDAR is
ray-cast from a few poses, so the map has free space, wall hits and unknown space beyond.
"""

import numpy as np

SIZE = 20.0                       # m, the border walls are at +-10 m
ORIGIN = (-SIZE / 2, -SIZE / 2)   # map origin like slam_toolbox's, so coordinates match RViz

# (centre x, centre y, size x, size y) in metres, from the 'obstacles' model in maze.sdf
WALLS = [
    (-6.5, -9, 1, 2), (-8.5, -6.5, 3, 1), (-3.5, -7, 1, 6), (2.5, -9, 1, 2), (7, -8.5, 2, 1),
    (-9, -0.5, 2, 1), (-8.5, -2.5, 1, 3), (-4.5, -1.5, 1, 1), (-6, 1, 2, 2), (-7.5, 4.5, 5, 1),
    (-3, 7.5, 4, 1), (0, 5.5, 2, 9), (0, -2.5, 2, 1), (-0.5, -1.5, 1, 1), (-0.5, -4.5, 1, 1),
    (0.5, -5.5, 3, 1), (2.5, -4.5, 3, 1), (4.5, -5.5, 3, 1), (6.5, -4.5, 3, 1), (8.5, -5.5, 3, 1),
    (9.5, -4.5, 1, 1), (3.5, -0.5, 1, 3), (7, 0.5, 6, 1), (7.5, 2, 1, 2), (1.5, 5.5, 1, 1),
    (2.5, 6, 1, 2), (3.5, 7.5, 1, 3), (4.5, 8.5, 1, 1), (5.5, 9, 1, 2), (6.5, 9.5, 1, 1),
    (4.5, 3, 1, 2), (5.5, 4, 1, 2), (6.5, 5, 1, 2), (7.5, 6, 1, 2), (8.5, 7, 1, 2),
    (9.5, 8, 1, 2),
]

# where the simulated robot has already been (world m) and how far its LiDAR sees
# (chosen so the nearest frontier is a small pocket and the 3:2 score picks a bigger one)
SCAN_POSES = [(0.0, 0.0), (-2.0, 0.0), (2.0, -1.5), (-2.0, -3.0)]
SCAN_RANGE = 3.5


def truth_grid(resolution):
    """Occupied mask of the whole world, ROS layout (row 0 = bottom)."""
    n = int(round(SIZE / resolution))
    occ = np.zeros((n, n), bool)
    occ[[0, -1], :] = occ[:, [0, -1]] = True            # border
    for cx, cy, sx, sy in WALLS:
        c0, c1 = [int(round((v - ORIGIN[0]) / resolution)) for v in (cx - sx / 2, cx + sx / 2)]
        r0, r1 = [int(round((v - ORIGIN[1]) / resolution)) for v in (cy - sy / 2, cy + sy / 2)]
        occ[max(r0, 0):r1, max(c0, 0):c1] = True
    return occ


def demo_grid(resolution, unknown=-1, free=0, occupied=100):
    """Return (grid, robot_cell): editor layout (row 0 = top), robot at the last scan pose."""
    occ = truth_grid(resolution)
    n = occ.shape[0]
    grid = np.full((n, n), unknown, np.int8)
    angles = np.linspace(0, 2 * np.pi, 1440, endpoint=False)
    steps = np.arange(0, SCAN_RANGE, resolution / 2)
    for px, py in SCAN_POSES:
        xs = (px - ORIGIN[0] + np.outer(np.cos(angles), steps)) / resolution
        ys = (py - ORIGIN[1] + np.outer(np.sin(angles), steps)) / resolution
        cols = np.clip(xs.astype(int), 0, n - 1)
        rows = np.clip(ys.astype(int), 0, n - 1)
        hit = occ[rows, cols]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), len(steps))
        for a in range(len(angles)):
            f = first[a]
            grid[rows[a, :f], cols[a, :f]] = np.where(grid[rows[a, :f], cols[a, :f]] == occupied,
                                                       occupied, free)
            if f < len(steps):
                grid[rows[a, f], cols[a, f]] = occupied
    px, py = SCAN_POSES[-1]
    robot = (int((px - ORIGIN[0]) / resolution), n - 1 - int((py - ORIGIN[1]) / resolution))
    return np.flipud(grid), robot
