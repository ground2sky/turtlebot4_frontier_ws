# import packages
import json
import numpy as np
from collections import deque
import math
import heapq  # NEW: Required for Dijkstra's Priority Queue

class OccupancyGridMap:
    def __init__(self, msg):
        info = msg["info"]
        self.width = info["width"]
        self.height = info["height"]
        self.resolution = info["resolution"]
        
        self.origin_x = info["origin"]["position"]["x"]
        self.origin_y = info["origin"]["position"]["y"]
        
        # Reshape the 1D list into a 2D numpy array: (row, col) -> (y, x)
        self.grid = np.array(msg["data"]).reshape((self.height, self.width))
    
    def is_in_bounds(self, x, y):
        """Check if grid coordinates are within the map"""
        return 0 <= x < self.width and 0 <= y < self.height
    
    def get_state(self, x, y):
        """Return the occupancy value (0: free, 100: obstacle, -1: unknown)."""
        return self.grid[y, x]
    
    def get_neighbors(self, x, y):
        """Yield valid 8-connected neighbors for the BFS"""
        # Offsets for 8 directions (dx, dy)
        directions = [
            (-1, 0), (1, 0), (0, -1), (0, 1),  # 4-way
            (-1, -1), (-1, 1), (1, -1), (1, 1) # dia
        ]
        
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if self.is_in_bounds(nx, ny):
                yield nx, ny
                
    def get_neighbors_4(self, x, y):
        """Yield valid 4-connected neighbors for the BFS"""
        directions = [
            (-1, 0), (1, 0), (0, -1), (0, 1),  # 4-way
        ]
        
        for dx, dy in directions:
            nx, ny = x + dx, y + dy
            if self.is_in_bounds(nx, ny):
                yield nx, ny
                
    def grid_to_world(self, x, y):
        """Convert a grid coordinate back to real-world meters."""
        real_x = (x * self.resolution) + self.origin_x
        real_y = (y * self.resolution) + self.origin_y
        
        return real_x, real_y
        
    
class RobotState:
    def __init__(self, pose_msg, grid_map):
        self.real_x = pose_msg["pose"]["position"]["x"]
        self.real_y = pose_msg["pose"]["position"]["y"]
        self.grid_x = int((self.real_x - grid_map.origin_x) / grid_map.resolution)
        self.grid_y = int((self.real_y - grid_map.origin_y) / grid_map.resolution)
        
    def get_grid_start(self):
        return self.grid_x, self.grid_y


class Frontier:
    def __init__(self):
        self.cells = [] # List of (x, y) grid coordinates
    
    def add_cell(self, x, y):
        self.cells.append((x, y))
        
    def get_size(self):
        """Returns the number of cells in this frontier (useful for noise filtering)."""
        return len(self.cells)
    
    def get_centroid(self):
            """
            Calculates the mathematical center, then returns the actual 
            frontier cell that is closest to that center.
            """
            if not self.cells:
                return None
            
            cells_array = np.array(self.cells)
            
            # 1. Calculate the mathematical mean (could be floating point / outside cluster)
            mean_centroid = np.mean(cells_array, axis=0)
            
            # 2. Calculate Euclidean distance from the mean to all cells in the cluster
            distances = np.linalg.norm(cells_array - mean_centroid, axis=1)
            
            # 3. Find the index of the cell with the minimum distance
            closest_index = np.argmin(distances)
            
            # 4. Return that exact cell
            best_cell = self.cells[closest_index]
            
            return best_cell[0], best_cell[1]      


    def get_optimal_goal(self, distance_matrix):
        """
        Uses the Dijkstra distance matrix to find the exact cell in this 
        frontier that requires the shortest travel path from the robot.
        """
        if not self.cells:
            return None
            
        # Extract the travel cost for every cell in this frontier
        costs = [distance_matrix[y, x] for x, y in self.cells]
        
        # Find the index of the cell with the lowest cost
        best_index = np.argmin(costs)
        
        return self.cells[best_index]     

class WavefrontDetector:
    def __init__(self, min_frontier_size=3):
        self.min_frontier_size = min_frontier_size

    def is_frontier_cell(self, grid_map, x, y) -> bool:
        if grid_map.get_state(x, y) != 0:
            return False
        return any(grid_map.get_state(nx, ny) == -1 for nx, ny in grid_map.get_neighbors(x, y))

    def find_frontiers(self, grid_map, robot_state):
        frontiers = []
        frontier_closed = np.zeros(
            (grid_map.height, grid_map.width), dtype=bool)
        dist = np.full((grid_map.height, grid_map.width), np.inf)
        open_list = []

        sx, sy = robot_state.get_grid_start()
        if not grid_map.is_in_bounds(sx, sy):
            return [], [], [], []

        dist[sy, sx] = 0.0
        heapq.heappush(open_list, (0.0, sx, sy))

        while open_list:
            cost, px, py = heapq.heappop(open_list)
            if cost > dist[py, px]:
                continue

            if not frontier_closed[py, px] and self.is_frontier_cell(grid_map, px, py):
                fr = Frontier()
                q = deque([(px, py)])
                frontier_closed[py, px] = True
                while q:
                    qx, qy = q.popleft()
                    fr.add_cell(qx, qy)
                    for nx, ny in grid_map.get_neighbors_4(qx, qy):
                        if not frontier_closed[ny, nx] and self.is_frontier_cell(grid_map, nx, ny):
                            frontier_closed[ny, nx] = True
                            q.append((nx, ny))
                if fr.get_size() >= self.min_frontier_size:
                    frontiers.append(fr)

            for nx, ny in grid_map.get_neighbors(px, py):
                if grid_map.get_state(nx, ny) == 0:
                    new_cost = cost + \
                        (1.0 if (nx == px or ny == py) else 1.414)
                    if new_cost < dist[ny, nx]:
                        dist[ny, nx] = new_cost
                        heapq.heappush(open_list, (new_cost, nx, ny))

        goals_grid, goals_world, path_costs = [], [], []
        for f in frontiers:
            gx, gy = f.get_centroid()
            goals_grid.append((gx, gy))
            goals_world.append(grid_map.grid_to_world(gx, gy))
            path_costs.append(dist[gy, gx])

        return frontiers, goals_grid, goals_world, path_costs

    def get_frontiers_in_radius(self, grid_map, world_x, world_y, radius_m) -> list:
        """Frontier cells (x, y) inside the circle of radius_m metres around (world_x, world_y)."""
        res = grid_map.resolution
        center_x = int((world_x - grid_map.origin_x) // res)
        center_y = int((world_y - grid_map.origin_y) // res)
        r = int(radius_m / res)

        # bounding box of the circle plus a 1-cell border, so every cell inside
        # the circle still sees all of its 8 neighbours
        x0, x1 = max(center_x - r - 1, 0), min(center_x + r + 2, grid_map.width)
        y0, y1 = max(center_y - r - 1, 0), min(center_y + r + 2, grid_map.height)
        if x0 >= x1 or y0 >= y1:
            return []
        sub = grid_map.grid[y0:y1, x0:x1]
        h, w = sub.shape

        # free cell with at least one unknown 8-neighbour (same rule as is_frontier_cell)
        unknown = np.pad(sub == -1, 1)
        near_unknown = np.zeros((h, w), dtype=bool)
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx or dy:
                    near_unknown |= unknown[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
        frontier = (sub == 0) & near_unknown

        yy, xx = np.ogrid[y0:y1, x0:x1]
        frontier &= (xx - center_x) ** 2 + (yy - center_y) ** 2 <= r * r

        ys, xs = np.nonzero(frontier)
        return list(zip((xs + x0).tolist(), (ys + y0).tolist()))

    def get_frontier_clusters_in_radius(self, grid_map, world_x, world_y, radius_m) -> list:
        """Connected groups (4-neighbour, like find_frontiers) of the frontier cells inside the circle."""
        cells = set(self.get_frontiers_in_radius(grid_map, world_x, world_y, radius_m))
        clusters = []
        while cells:
            start = cells.pop()
            cluster, queue = [start], deque([start])
            while queue:
                x, y = queue.popleft()
                for nx, ny in grid_map.get_neighbors_4(x, y):
                    if (nx, ny) in cells:
                        cells.remove((nx, ny))
                        cluster.append((nx, ny))
                        queue.append((nx, ny))
            clusters.append(cluster)
        return clusters

# main loop
if __name__ == "__main__":
    with open('ros2_snapshot.json', 'r') as file:
        map_snapshot = json.load(file)
        
    grid_map = OccupancyGridMap(map_snapshot["msg"])
    robot_state = RobotState(map_snapshot["robot_pose"], grid_map)
    
    detector = WavefrontDetector(min_frontier_size=3)
    
    frontiers, goals_grid, goals_world, path_costs = detector.find_frontiers(grid_map, robot_state)
    
    print(f"Found {len(frontiers)} frontiers.\n")
    
    if frontiers:
        for i in range(len(frontiers)):
            meters_cost = path_costs[i] * grid_map.resolution
            
            print(f"--- Frontier {i} ---")
            print(f"Size: {frontiers[i].get_size()} cells")
            print(f"Centroid Cell (Grid Indices): {goals_grid[i]}")
            print(f"Exact Coordinates: x={goals_world[i][0]:.3f}, y={goals_world[i][1]:.3f}")
            print(f"Driving Path Distance: {meters_cost:.3f} meters\n")
            
        # Select the frontier whose centroid is the closest drive
        closest_idx = min(range(len(frontiers)), key=lambda i: path_costs[i])
        closest_dist = path_costs[closest_idx] * grid_map.resolution
        
        print("==================================================")
        print(f"ACTION: Navigating to Frontier {closest_idx}!")
        print(f"Its centroid is the closest reachable target at {closest_dist:.3f} meters driving distance.")
        print("==================================================")