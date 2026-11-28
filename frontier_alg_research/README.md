# Frontier explorer sandbox

Draw an occupancy grid and watch the explorer decide, live after every edit.
It imports the node's algorithm (`../src/frontier_explorer/frontier_explorer/wave_front.py`)
instead of keeping a copy, so it always shows the current logic.

```bash
uv run main.py
```

What you see:

- **pink**: free cells inside the inflated zone (robot radius 0.19 m), like the Nav2 costmap's cost >= 99
- **cyan / orange**: frontier cells, reachable / unreachable (clusters of 10+ cells)
- **numbered dots**: candidate goals, ranked by `score = w * gain/max - (1 - w) * cost/max` (grey after rank 10, which the node would not check with the planner)
- **magenta ring**: the chosen goal, with its 2.5 m gain circle. **Green ring**: what nearest-first would choose.
- **goal check circle** (1 m): green = a frontier of 10+ cells is left, the robot keeps driving; red = the node would cancel. Pin the goal (P), reveal the area around it, and watch it flip.

Mouse: left = paint, right drag = pan, wheel = zoom.
Keys: `1-5` brush size, `[` `]` gain weight -/+ 0.1, `C` costmap on/off, `P` pin goal, `ESC` quit.

The settings at the top of `main.py` mirror the node's constants (`FrontierExplorerNode`).
Maps are saved in `maps.db` (SQLite, `map_storage.py`); grid cells are 0.05 m.
