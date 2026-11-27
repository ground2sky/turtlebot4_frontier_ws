"""
Render an OccupancyGrid (plus robot, start, trajectory, failed goals) to a PNG.

Pure numpy + Pillow, no ROS imports, so it can be tested on its own.
"""
import math
import os

import numpy as np

# colours (RGB)
UNKNOWN = 205
TRAJECTORY = (0, 110, 255)
START = (0, 170, 60)
ROBOT = (220, 30, 30)
FAILED = (200, 0, 200)


def save_map_png(path, grid, resolution, origin, robot=None, start=None,
                 trajectory=(), failed_goals=(), target_px=900):
    """
    Save the map with overlays as a PNG and return its path.

    path         : output file (parent folders are created)
    grid         : (h, w) int8 array, OccupancyGrid convention (-1 unknown, 0..100 occupancy)
    resolution   : metres per cell
    origin       : (x, y) of grid cell (0, 0) in the map frame
    robot        : (x, y, yaw) in the map frame, or None
    start        : (x, y) or None
    trajectory   : iterable of (x, y)
    failed_goals : iterable of (x, y)
    target_px    : the longer image side is scaled up to roughly this many pixels
    """
    from PIL import Image, ImageDraw  # ImportError here means Pillow is missing

    h, w = grid.shape
    ox, oy = origin

    # crop to the explored area (+ margin), so a huge empty map does not give a tiny drawing
    ys, xs = np.where(grid != -1)
    if len(xs) == 0:
        raise ValueError('map contains no known cells')
    margin = 10
    x0, x1 = max(xs.min() - margin, 0), min(xs.max() + margin + 1, w)
    y0, y1 = max(ys.min() - margin, 0), min(ys.max() + margin + 1, h)
    grid = grid[y0:y1, x0:x1]
    ch, cw = grid.shape

    # unknown = grey, free = white, occupied = black
    rgb = np.full((ch, cw, 3), UNKNOWN, dtype=np.uint8)
    rgb[(grid >= 0) & (grid < 50)] = 255
    rgb[grid >= 50] = 0
    rgb = np.flipud(rgb)  # grid row 0 is the BOTTOM of the map, image row 0 is the top

    scale = max(1, target_px // max(cw, ch))
    img = Image.fromarray(rgb).resize((cw * scale, ch * scale), Image.NEAREST)
    draw = ImageDraw.Draw(img)

    def px(x, y):
        """Convert map-frame metres to image pixels (y axis flipped)."""
        return (((x - ox) / resolution - x0) * scale,
                (ch - ((y - oy) / resolution - y0)) * scale)

    def radius_px(metres, minimum=3):
        return max(minimum, metres / resolution * scale)

    # trajectory (under everything else)
    pts = [px(x, y) for x, y in trajectory]
    if len(pts) > 1:
        draw.line(pts, fill=TRAJECTORY, width=max(2, scale // 2))

    # failed / blacklisted goals as crosses
    for gx, gy in failed_goals:
        cx, cy = px(gx, gy)
        r = radius_px(0.15)
        draw.line([(cx - r, cy - r), (cx + r, cy + r)], fill=FAILED, width=2)
        draw.line([(cx - r, cy + r), (cx + r, cy - r)], fill=FAILED, width=2)

    # start position
    if start is not None:
        cx, cy = px(start[0], start[1])
        r = radius_px(0.15)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=START, outline=(0, 0, 0))

    # robot: physical-size circle + heading line
    if robot is not None:
        rx, ry, yaw = robot
        cx, cy = px(rx, ry)
        r = radius_px(0.17, minimum=5)
        draw.ellipse([cx - r, cy - r, cx + r, cy + r], fill=ROBOT, outline=(0, 0, 0))
        tip = px(rx + 0.35 * math.cos(yaw), ry + 0.35 * math.sin(yaw))
        draw.line([(cx, cy), tip], fill=(0, 0, 0), width=2)

    folder = os.path.dirname(path)
    if folder:
        os.makedirs(folder, exist_ok=True)
    img.save(path)
    return path
