import pygame
import sys
import json
import logging
import os
import time
import map_storage

# --- Import User's WFD Algorithm ---
try:
    from frontier_exploration import OccupancyGridMap, RobotState, WavefrontDetector
    WFD_AVAILABLE = True
except ImportError as e:
    WFD_AVAILABLE = False
    print(f"Warning: Could not import WFD algorithm classes. WFD buttons will be disabled. Error: {e}")

# --- Configure Root Logger ---
logging.basicConfig(
    level=logging.DEBUG, 
    format='%(asctime)s [%(levelname)s] %(message)s',
    datefmt='%H:%M:%S'
)
logger = logging.getLogger("map_editor")

# --- Constants ---
BG_COLOR = (30, 30, 30)
SIDEBAR_BG = (45, 45, 45)

# ROS 2 Standard Occupancy Values
UNKNOWN, FREE, OCCUPIED, PLACE_ROBOT = -1, 0, 100, 3

COLORS = {UNKNOWN: (150, 150, 150), FREE: (255, 255, 255), OCCUPIED: (0, 0, 0)}
ROBOT_COLOR = (255, 50, 50)
GRID_LINE_COLOR = (200, 200, 200) 
SELECT_COLOR = (0, 180, 255)

# Frontier visualization colors
FRONTIER_COLOR = (255, 255, 150)       # Light Yellow for frontier cells
GOAL_COLOR = (255, 50, 200)            # Hot Pink for normal goals
TARGET_GOAL_COLOR = (50, 255, 50)      # Bright Green for the chosen closest goal
LOCAL_FRONTIER_COLOR = (0, 255, 255)   # Cyan for local radius search

MIN_CELL_SIZE, MAX_CELL_SIZE = 5, 100
SIDEBAR_WIDTH = 280

# ==========================================
# CUSTOM PYGAME UI MODALS
# ==========================================

def pygame_prompt_text(screen, title, prompt, default_text="", numbers_only=False):
    logger.debug(f"Opening native Pygame text prompt: {title}")
    background = screen.copy()
    overlay = pygame.Surface(screen.get_size(), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 180)) 
    
    font = pygame.font.SysFont(None, 28)
    title_font = pygame.font.SysFont(None, 36)
    clock = pygame.time.Clock()
    
    rect_w, rect_h = 450, 200
    rect_x = (screen.get_width() - rect_w) // 2
    rect_y = (screen.get_height() - rect_h) // 2
    modal_rect = pygame.Rect(rect_x, rect_y, rect_w, rect_h)
    
    input_text = default_text
    
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_RETURN:
                    return input_text.strip()
                elif event.key == pygame.K_ESCAPE:
                    return None
                elif event.key == pygame.K_BACKSPACE:
                    input_text = input_text[:-1]
                else:
                    char = event.unicode
                    if char.isprintable():
                        if numbers_only and not char.isdigit():
                            continue
                        input_text += char

        screen.blit(background, (0, 0))
        screen.blit(overlay, (0, 0))
        
        pygame.draw.rect(screen, (50, 50, 50), modal_rect, border_radius=8)
        pygame.draw.rect(screen, (150, 150, 150), modal_rect, width=2, border_radius=8)
        
        screen.blit(title_font.render(title, True, (255, 255, 255)), (rect_x + 20, rect_y + 20))
        screen.blit(font.render(prompt, True, (200, 200, 200)), (rect_x + 20, rect_y + 70))
        screen.blit(font.render("(Press ENTER to confirm, ESC to cancel)", True, (120, 120, 120)), (rect_x + 20, rect_y + 160))
        
        input_rect = pygame.Rect(rect_x + 20, rect_y + 110, rect_w - 40, 40)
        pygame.draw.rect(screen, (30, 30, 30), input_rect, border_radius=4)
        pygame.draw.rect(screen, SELECT_COLOR, input_rect, width=2, border_radius=4)
        
        cursor = "_" if (pygame.time.get_ticks() // 500) % 2 == 0 else ""
        txt_surf = font.render(input_text + cursor, True, (255, 255, 255))
        screen.blit(txt_surf, (input_rect.x + 10, input_rect.y + 10))
        
        pygame.display.flip()
        clock.tick(60)

def pygame_prompt_list(screen, title, options):
    logger.debug(f"Opening native Pygame list prompt: {title}")
    if not options:
        logger.warning("No options provided to list modal.")
        return None

    background = screen.copy()
    overlay = pygame.Surface(screen.get_size(), pygame.SRCALPHA)
    overlay.fill((0, 0, 0, 180))
    
    font = pygame.font.SysFont(None, 26)
    title_font = pygame.font.SysFont(None, 36)
    clock = pygame.time.Clock()
    
    rect_w, rect_h = 500, 500
    rect_x = (screen.get_width() - rect_w) // 2
    rect_y = (screen.get_height() - rect_h) // 2
    modal_rect = pygame.Rect(rect_x, rect_y, rect_w, rect_h)
    
    scroll_y = 0
    item_h = 45
    list_rect = pygame.Rect(rect_x + 20, rect_y + 80, rect_w - 40, rect_h - 110)
    
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                pygame.quit()
                sys.exit()
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    return None
            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:
                    mx, my = event.pos
                    if list_rect.collidepoint((mx, my)):
                        rel_y = my - list_rect.y - scroll_y
                        idx = int(rel_y // item_h)
                        if 0 <= idx < len(options):
                            return options[idx]['value']
                    elif not modal_rect.collidepoint((mx, my)):
                        return None 
                elif event.button == 4:
                    scroll_y = min(0, scroll_y + 30)
                elif event.button == 5:
                    max_scroll = min(0, list_rect.height - (len(options) * item_h))
                    scroll_y = max(max_scroll, scroll_y - 30)

        screen.blit(background, (0, 0))
        screen.blit(overlay, (0, 0))
        
        pygame.draw.rect(screen, (50, 50, 50), modal_rect, border_radius=8)
        pygame.draw.rect(screen, (150, 150, 150), modal_rect, width=2, border_radius=8)
        
        screen.blit(title_font.render(title, True, (255, 255, 255)), (rect_x + 20, rect_y + 20))
        screen.blit(font.render("Click a map to select, Scroll to view, ESC to cancel", True, (150, 150, 150)), (rect_x + 20, rect_y + 55))
        
        screen.set_clip(list_rect)
        for i, opt in enumerate(options):
            iy = list_rect.y + scroll_y + i * item_h
            item_rect = pygame.Rect(list_rect.x, iy, list_rect.width, item_h)
            
            if item_rect.collidepoint(pygame.mouse.get_pos()):
                pygame.draw.rect(screen, (80, 80, 80), item_rect)
            
            txt = font.render(opt['display'], True, (255, 255, 255))
            screen.blit(txt, (item_rect.x + 10, item_rect.y + 12))
            pygame.draw.line(screen, (70, 70, 70), (item_rect.x, item_rect.bottom - 1), (item_rect.right, item_rect.bottom - 1))
            
        screen.set_clip(None)
        pygame.display.flip()
        clock.tick(60)

# ==========================================
# MAIN APPLICATION
# ==========================================

def main():
    logger.info("Starting Occupancy Grid Map Editor.")
    map_storage.initialize_database()

    pygame.init()
    width, height = 1100, 750
    screen = pygame.display.set_mode((width, height))
    pygame.display.set_caption("Occupancy Grid Map Editor (ROS 2 Compatible)")
    clock = pygame.time.Clock()
    
    font_large = pygame.font.SysFont(None, 28)
    font_small = pygame.font.SysFont(None, 22)

    def draw_text(text, x, y, color=(220, 220, 220), use_small=False):
        font = font_small if use_small else font_large
        surf = font.render(text, True, color)
        screen.blit(surf, (x, y))

    # Editor State 
    grid = [[UNKNOWN for _ in range(40)] for _ in range(40)]
    current_map_name = None
    robot_x, robot_y = 20, 20
    
    cell_size = 20
    offset_x, offset_y = 50, 50
    
    selected_state = FREE
    dragging = False
    
    view_w = width - SIDEBAR_WIDTH
    sb_x = view_w
    
    # Visualization Data Stores
    display_frontiers = []
    local_frontiers = []
    active_search_radius_m = 0.0

    def paint_at(pos):
        nonlocal robot_x, robot_y, active_search_radius_m
        mx, my = pos
        if mx < view_w:
            col = (mx - offset_x) // cell_size
            row = (my - offset_y) // cell_size
            if 0 <= row < len(grid) and 0 <= col < len(grid[0]):
                if selected_state == PLACE_ROBOT:
                    if robot_x != col or robot_y != row:
                        robot_x, robot_y = col, row
                        display_frontiers.clear()
                        local_frontiers.clear()
                        active_search_radius_m = 0.0
                elif grid[row][col] != selected_state:
                    grid[row][col] = selected_state
                    display_frontiers.clear()
                    local_frontiers.clear()
                    active_search_radius_m = 0.0

    state_buttons = {
        UNKNOWN: {"label": "GRAY: Unknown (-1)", "color": COLORS[UNKNOWN]},
        FREE: {"label": "WHITE: Free (0)", "color": COLORS[FREE]},
        OCCUPIED: {"label": "BLACK: Occupied (100)", "color": COLORS[OCCUPIED]},
        PLACE_ROBOT: {"label": "RED: Move Robot", "color": ROBOT_COLOR},
    }
    
    ui_rects = {}

    logger.info("Entering main Pygame loop.")
    
    while True:
        # Dynamically set the Action Button labels so they can toggle
        action_buttons = {
            "new": "New Map", 
            "save": "Save Map (DB)", 
            "load": "Load Map (DB)", 
            "wfd_toggle": "Clear Overlays" if (display_frontiers or local_frontiers) else "Find Frontiers (WFD)",
            "radius_search": "Search in Diameter",
            "export": "Export ROS 2 JSON", 
            "delete": "Delete Map (DB)"
        }

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                logger.info("Application closed by user.")
                pygame.quit()
                sys.exit()
                
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    pygame.quit()
                    sys.exit()
                elif event.key == pygame.K_UP: offset_y += 30
                elif event.key == pygame.K_DOWN: offset_y -= 30
                elif event.key == pygame.K_LEFT: offset_x += 30
                elif event.key == pygame.K_RIGHT: offset_x -= 30

            elif event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1: 
                    pos = event.pos
                    if pos[0] >= sb_x:
                        for key, rect in ui_rects.items():
                            if rect.collidepoint(pos):
                                logger.debug(f"Sidebar clicked: {key}")
                                
                                if key in state_buttons:
                                    selected_state = key
                                    
                                elif key == "new":
                                    cols_str = pygame_prompt_text(screen, "New Map", "Number of columns (M):", numbers_only=True)
                                    if cols_str:
                                        rows_str = pygame_prompt_text(screen, "New Map", "Number of rows (N):", numbers_only=True)
                                        if rows_str:
                                            c, r = int(cols_str), int(rows_str)
                                            grid = [[UNKNOWN for _ in range(c)] for _ in range(r)]
                                            robot_x, robot_y = c // 2, r // 2
                                            current_map_name = None
                                            offset_x, offset_y = 50, 50
                                            display_frontiers.clear()
                                            local_frontiers.clear()
                                            active_search_radius_m = 0.0
                                            
                                elif key == "save":
                                    name = pygame_prompt_text(screen, "Save Map", "Enter map name:", current_map_name or "")
                                    if name:
                                        try:
                                            map_storage.save_map(name, grid, robot_x, robot_y)
                                            current_map_name = name
                                        except Exception as e:
                                            logger.error(f"Failed to save map: {e}")
                                            
                                elif key == "load":
                                    maps = map_storage.list_maps()
                                    if maps:
                                        opts = [{'display': f"{m['name']} ({m['cols']}x{m['rows']})", 'value': m} for m in maps]
                                        record = pygame_prompt_list(screen, "Load Map", opts)
                                        if record:
                                            grid = json.loads(record["grid_json"])
                                            robot_x, robot_y = record["robot_x"], record["robot_y"]
                                            current_map_name = record["name"]
                                            offset_x, offset_y = 50, 50
                                            display_frontiers.clear()
                                            local_frontiers.clear()
                                            active_search_radius_m = 0.0
                                    else:
                                        logger.warning("No maps found in DB to load.")
                                        
                                elif key == "wfd_toggle":
                                    if display_frontiers or local_frontiers:
                                        display_frontiers.clear()
                                        local_frontiers.clear()
                                        active_search_radius_m = 0.0
                                        logger.debug("Cleared all overlays.")
                                    else:
                                        if not WFD_AVAILABLE:
                                            logger.error("WFD classes not available. Please ensure frontier_exploration.py exists.")
                                            continue
                                            
                                        logger.info("Executing WavefrontDetector on current grid...")
                                        
                                        resolution = 0.05 
                                        w_len = len(grid[0])
                                        h_len = len(grid)
                                        origin_x = -(w_len * resolution) / 2.0
                                        origin_y = -(h_len * resolution) / 2.0
                                        
                                        r_world_x = origin_x + (robot_x * resolution) + (resolution / 2.0)
                                        r_world_y = origin_y + ((h_len - 1 - robot_y) * resolution) + (resolution / 2.0)
                                        
                                        flattened_data = []
                                        for r in reversed(grid):
                                            flattened_data.extend(r)
                                            
                                        export_data = {
                                            "msg": {
                                                "info": {
                                                    "resolution": resolution,
                                                    "width": w_len,
                                                    "height": h_len,
                                                    "origin": {
                                                        "position": {"x": origin_x, "y": origin_y, "z": 0.0},
                                                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
                                                    }
                                                },
                                                "data": flattened_data
                                            },
                                            "robot_pose": {
                                                "pose": {
                                                    "position": {"x": r_world_x, "y": r_world_y, "z": 0.0},
                                                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.7071, "w": 0.7071}
                                                }
                                            }
                                        }
                                        
                                        try:
                                            grid_map = OccupancyGridMap(export_data["msg"])
                                            robot_state = RobotState(export_data["robot_pose"], grid_map)
                                            
                                            detector = WavefrontDetector(min_frontier_size=3)
                                            frontiers, goals_grid, goals_world, path_costs = detector.find_frontiers(grid_map, robot_state)
                                            
                                            display_frontiers.clear()
                                            
                                            if frontiers:
                                                closest_idx = min(range(len(frontiers)), key=lambda i: path_costs[i])
                                            else:
                                                closest_idx = -1
                                            
                                            for i, f in enumerate(frontiers):
                                                pygame_cells = []
                                                for (ros_x, ros_y) in f.cells:
                                                    pygame_cells.append((ros_x, h_len - 1 - ros_y))
                                                
                                                ros_gx, ros_gy = goals_grid[i]
                                                display_frontiers.append({
                                                    "cells": pygame_cells,
                                                    "goal": (ros_gx, h_len - 1 - ros_gy),
                                                    "is_target": (i == closest_idx),
                                                    "cost": path_costs[i] * resolution
                                                })
                                                
                                            logger.info(f"WFD executed successfully. Found {len(frontiers)} frontier groups.")
                                        except Exception as e:
                                            logger.error(f"Error executing WFD algorithm: {e}")

                                elif key == "radius_search":
                                    if not WFD_AVAILABLE:
                                        logger.error("WFD classes not available.")
                                        continue
                                        
                                    dia_str = pygame_prompt_text(screen, "Search in Diameter", "Enter diameter (meters):", numbers_only=False)
                                    if dia_str:
                                        try:
                                            diameter = float(dia_str)
                                            radius_m = diameter / 2.0
                                            
                                            logger.info(f"Searching for frontiers in radius: {radius_m}m")
                                            
                                            resolution = 0.05 
                                            w_len = len(grid[0])
                                            h_len = len(grid)
                                            origin_x = -(w_len * resolution) / 2.0
                                            origin_y = -(h_len * resolution) / 2.0
                                            
                                            r_world_x = origin_x + (robot_x * resolution) + (resolution / 2.0)
                                            r_world_y = origin_y + ((h_len - 1 - robot_y) * resolution) + (resolution / 2.0)
                                            
                                            flattened_data = []
                                            for r in reversed(grid):
                                                flattened_data.extend(r)
                                                
                                            export_data = {
                                                "info": {
                                                    "resolution": resolution,
                                                    "width": w_len,
                                                    "height": h_len,
                                                    "origin": {
                                                        "position": {"x": origin_x, "y": origin_y, "z": 0.0},
                                                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
                                                    }
                                                },
                                                "data": flattened_data
                                            }
                                            
                                            grid_map = OccupancyGridMap(export_data)
                                            detector = WavefrontDetector(min_frontier_size=3)
                                            
                                            raw_cells = detector.get_frontiers_in_radius(grid_map, r_world_x, r_world_y, radius_m)
                                            
                                            local_frontiers.clear()
                                            for (ros_x, ros_y) in raw_cells:
                                                local_frontiers.append((ros_x, h_len - 1 - ros_y))
                                                
                                            active_search_radius_m = radius_m
                                            logger.info(f"Found {len(local_frontiers)} raw frontier cells in radius.")
                                            
                                        except ValueError:
                                            logger.error("Invalid diameter input. Please enter a number.")
                                        except Exception as e:
                                            logger.error(f"Error during radius search: {e}")
                                        
                                elif key == "export":
                                    export_name = pygame_prompt_text(screen, "Export ROS 2 JSON", "Filename (without .json):", current_map_name or "ros2_snapshot")
                                    if export_name:
                                        resolution = 0.05 
                                        width = len(grid[0])
                                        height = len(grid)
                                        origin_x = -(width * resolution) / 2.0
                                        origin_y = -(height * resolution) / 2.0
                                        
                                        robot_world_x = origin_x + (robot_x * resolution) + (resolution / 2.0)
                                        robot_world_y = origin_y + ((height - 1 - robot_y) * resolution) + (resolution / 2.0)
                                        
                                        flattened_data = []
                                        for row in reversed(grid):
                                            flattened_data.extend(row)
                                            
                                        curr_time = time.time()
                                        sec = int(curr_time)
                                        nanosec = int((curr_time - sec) * 1e9)
                                        
                                        export_data = {
                                            "t": curr_time,
                                            "stamp": curr_time,
                                            "msg": {
                                                "header": {
                                                    "stamp": {"sec": sec, "nanosec": nanosec},
                                                    "frame_id": "map"
                                                },
                                                "info": {
                                                    "map_load_time": {"sec": sec, "nanosec": nanosec},
                                                    "resolution": resolution,
                                                    "width": width,
                                                    "height": height,
                                                    "origin": {
                                                        "position": {"x": origin_x, "y": origin_y, "z": 0.0},
                                                        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}
                                                    }
                                                },
                                                "data": flattened_data
                                            },
                                            "robot_pose": {
                                                "header": {
                                                    "stamp": {"sec": sec, "nanosec": nanosec},
                                                    "frame_id": "map"
                                                },
                                                "pose": {
                                                    "position": {"x": robot_world_x, "y": robot_world_y, "z": 0.0},
                                                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.7071, "w": 0.7071}
                                                }
                                            }
                                        }
                                        
                                        filename = f"{export_name}.json"
                                        try:
                                            with open(filename, 'w') as f:
                                                json.dump(export_data, f, indent=4)
                                            logger.info(f"Successfully exported ROS 2 JSON to {os.path.abspath(filename)}")
                                        except Exception as e:
                                            logger.error(f"Failed to export JSON file: {e}")
                                        
                                elif key == "delete":
                                    maps = map_storage.list_maps()
                                    if maps:
                                        opts = [{'display': f"{m['name']} ({m['cols']}x{m['rows']})", 'value': m['name']} for m in maps]
                                        name_to_delete = pygame_prompt_list(screen, "Delete Map", opts)
                                        if name_to_delete:
                                            map_storage.delete_map(name_to_delete)
                                            if name_to_delete == current_map_name:
                                                current_map_name = None
                    else:
                        dragging = True
                        paint_at(pos)
                        
                elif event.button == 4 or event.button == 5:
                    old_size = cell_size
                    cell_size = min(MAX_CELL_SIZE, cell_size + 2) if event.button == 4 else max(MIN_CELL_SIZE, cell_size - 2)
                    if cell_size != old_size:
                        mx, my = event.pos
                        offset_x = mx - int((mx - offset_x) * cell_size / old_size)
                        offset_y = my - int((my - offset_y) * cell_size / old_size)
                        
            elif event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    dragging = False
                    
            elif event.type == pygame.MOUSEMOTION and dragging:
                paint_at(event.pos)

        # --- Draw Canvas ---
        screen.fill(BG_COLOR)
        map_rect = pygame.Rect(0, 0, view_w, height)
        screen.set_clip(map_rect)
        
        # 1. Draw base grid
        for row in range(len(grid)):
            for col in range(len(grid[row])):
                x = offset_x + col * cell_size
                y = offset_y + row * cell_size
                rect = pygame.Rect(x, y, cell_size, cell_size)
                if map_rect.colliderect(rect):
                    pygame.draw.rect(screen, COLORS[grid[row][col]], rect)
                    pygame.draw.rect(screen, GRID_LINE_COLOR, rect, 1)
                    
        # 2. Draw Local Radius Search Overlays (Cyan)
        if local_frontiers and active_search_radius_m > 0:
            for (cx, cy) in local_frontiers:
                x = offset_x + cx * cell_size
                y = offset_y + cy * cell_size
                rect = pygame.Rect(x, y, cell_size, cell_size)
                if map_rect.colliderect(rect):
                    pygame.draw.rect(screen, LOCAL_FRONTIER_COLOR, rect)
                    pygame.draw.rect(screen, (0, 150, 150), rect, 1)
            
            # Draw Search Boundary Circle
            radius_px = int((active_search_radius_m / 0.05) * cell_size)
            cent_x = offset_x + robot_x * cell_size + (cell_size / 2)
            cent_y = offset_y + robot_y * cell_size + (cell_size / 2)
            pygame.draw.circle(screen, LOCAL_FRONTIER_COLOR, (cent_x, cent_y), radius_px, 2)

        # 3. Draw Global Frontier Overlays
        font_tiny = pygame.font.SysFont(None, max(14, int(cell_size * 0.75)))
        for idx, f_data in enumerate(display_frontiers):
            cells = f_data["cells"]
            goal = f_data["goal"]
            is_target = f_data.get("is_target", False)
            
            for (cx, cy) in cells:
                x = offset_x + cx * cell_size
                y = offset_y + cy * cell_size
                rect = pygame.Rect(x, y, cell_size, cell_size)
                if map_rect.colliderect(rect):
                    pygame.draw.rect(screen, FRONTIER_COLOR, rect)
                    pygame.draw.rect(screen, (200, 200, 0), rect, 1)
                    
                    cent_x = x + (cell_size / 2)
                    cent_y = y + (cell_size / 2)
                    txt_surf = font_tiny.render(str(idx), True, (0, 0, 0)) 
                    screen.blit(txt_surf, txt_surf.get_rect(center=(cent_x, cent_y)))
                    
            if goal:
                gx, gy = goal
                x = offset_x + gx * cell_size
                y = offset_y + gy * cell_size
                rect = pygame.Rect(x, y, cell_size, cell_size)
                if map_rect.colliderect(rect):
                    if is_target:
                        pygame.draw.rect(screen, TARGET_GOAL_COLOR, rect)
                        pygame.draw.rect(screen, (0, 150, 0), rect, 2)
                    else:
                        pygame.draw.rect(screen, GOAL_COLOR, rect)
                        pygame.draw.rect(screen, (200, 0, 100), rect, 2)
                    
                    cent_x = x + (cell_size / 2)
                    cent_y = y + (cell_size / 2)
                    
                    radius = max(8, cell_size // 3)
                    pygame.draw.circle(screen, (255, 255, 255), (cent_x, cent_y), radius)
                    pygame.draw.circle(screen, (0, 0, 0), (cent_x, cent_y), radius, 1)
                    
                    txt_surf = font_tiny.render(str(idx), True, (0, 0, 0))
                    screen.blit(txt_surf, txt_surf.get_rect(center=(cent_x, cent_y)))
                    
        # 4. Draw Robot marker
        r_center = (offset_x + robot_x * cell_size + cell_size // 2,
                    offset_y + robot_y * cell_size + cell_size // 2)
        pygame.draw.circle(screen, ROBOT_COLOR, r_center, max(3, cell_size // 2))
        
        screen.set_clip(None)

        # --- Draw Sidebar Layout ---
        pygame.draw.rect(screen, SIDEBAR_BG, (sb_x, 0, SIDEBAR_WIDTH, height))
        pygame.draw.line(screen, (70, 70, 70), (sb_x, 0), (sb_x, height), 2)
        
        pad_x = sb_x + 20
        btn_w = SIDEBAR_WIDTH - 40
        y_cursor = 20
        
        ui_rects.clear()

        # SECTION 1: MAP STATES
        draw_text("MAP STATES", pad_x, y_cursor)
        y_cursor += 30
        for state, info in state_buttons.items():
            rect = pygame.Rect(pad_x, y_cursor, btn_w, 30)
            ui_rects[state] = rect
            pygame.draw.rect(screen, info["color"], rect, border_radius=4)
            border_color = SELECT_COLOR if selected_state == state else (80, 80, 80)
            pygame.draw.rect(screen, border_color, rect, width=3 if selected_state == state else 1, border_radius=4)
            txt_col = (20, 20, 20) if state not in (OCCUPIED, PLACE_ROBOT) else (230, 230, 230)
            surf = font_small.render(info["label"], True, txt_col)
            screen.blit(surf, surf.get_rect(center=rect.center))
            y_cursor += 36
            
        y_cursor += 10
        pygame.draw.line(screen, (70, 70, 70), (pad_x, y_cursor), (sb_x + SIDEBAR_WIDTH - 20, y_cursor))
        y_cursor += 15

        # SECTION 2: MAP MANAGEMENT
        draw_text("MAP MANAGEMENT", pad_x, y_cursor)
        y_cursor += 30
        for key, label in action_buttons.items():
            rect = pygame.Rect(pad_x, y_cursor, btn_w, 28) 
            ui_rects[key] = rect
            is_hover = rect.collidepoint(pygame.mouse.get_pos())
            pygame.draw.rect(screen, (80, 80, 80) if is_hover else (60, 60, 60), rect, border_radius=4)
            pygame.draw.rect(screen, (100, 100, 100), rect, width=1, border_radius=4)
            
            if key == "wfd_toggle":
                if display_frontiers or local_frontiers:
                    txt_col = (255, 230, 100) 
                elif not WFD_AVAILABLE:
                    txt_col = (150, 150, 150) 
                else:
                    txt_col = (240, 240, 240)
            elif key == "radius_search" and not WFD_AVAILABLE:
                txt_col = (150, 150, 150)
            else:
                txt_col = (240, 240, 240)

            surf = font_small.render(label, True, txt_col)
            screen.blit(surf, surf.get_rect(center=rect.center))
            y_cursor += 34

        y_cursor += 10
        pygame.draw.line(screen, (70, 70, 70), (pad_x, y_cursor), (sb_x + SIDEBAR_WIDTH - 20, y_cursor))
        y_cursor += 15

        # SECTION 3: MAP INFORMATION
        draw_text("MAP INFORMATION", pad_x, y_cursor)
        y_cursor += 30
        
        c_unknown, c_free, c_occ = 0, 0, 0
        for row in grid:
            for val in row:
                if val == UNKNOWN: c_unknown += 1
                elif val == FREE: c_free += 1
                elif val == OCCUPIED: c_occ += 1
                
        info_lines = [
            f"Name: {current_map_name or 'Unsaved'}",
            f"Dimensions: {len(grid[0])}W x {len(grid)}H",
            f"Unknown (-1): {c_unknown}",
            f"Free (0): {c_free}",
            f"Occupied (100): {c_occ}",
            f"Robot Grid Pos: ({robot_x}, {robot_y})",
            f"Zoom Level: {cell_size}px",
        ]
        
        if display_frontiers:
            target_f = next((f for f in display_frontiers if f.get("is_target")), None)
            if target_f:
                info_lines.append(f"Target Cost: {target_f['cost']:.2f}m")
        
        if active_search_radius_m > 0:
            info_lines.append(f"Search Radius: {active_search_radius_m:.2f}m")
            info_lines.append(f"Local Frontier Cells: {len(local_frontiers)}")
        
        for line in info_lines:
            draw_text(line, pad_x, y_cursor, use_small=True)
            y_cursor += 25

        pygame.display.flip()
        clock.tick(60)

if __name__ == "__main__":
    main()