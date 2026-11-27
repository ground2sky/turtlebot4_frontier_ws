import json
import sqlite3
import logging
from pathlib import Path
from datetime import datetime, timezone

# Configure logger for the storage module
logger = logging.getLogger("map_storage")

DB_PATH = Path(__file__).resolve().parent / "maps.db"

def get_connection():
    conn = sqlite3.connect(DB_PATH)
    conn.row_factory = sqlite3.Row
    return conn

def initialize_database():
    logger.info(f"Initializing database at {DB_PATH}")
    try:
        with get_connection() as conn:
            conn.execute("""
                CREATE TABLE IF NOT EXISTS maps (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    name TEXT NOT NULL UNIQUE,
                    rows INTEGER NOT NULL,
                    cols INTEGER NOT NULL,
                    grid_json TEXT NOT NULL,
                    robot_x INTEGER NOT NULL DEFAULT 0,
                    robot_y INTEGER NOT NULL DEFAULT 0,
                    created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL
                )
            """)
        logger.info("Database initialized successfully.")
    except Exception as e:
        logger.error(f"Failed to initialize database: {e}")

def save_map(name, grid, robot_x, robot_y):
    name = name.strip()
    if not name:
        logger.warning("Attempted to save map with empty name.")
        raise ValueError("Map name cannot be empty.")
    if not grid or not grid[0]:
        logger.warning("Attempted to save an empty grid.")
        raise ValueError("Grid cannot be empty.")
    
    rows = len(grid)
    cols = len(grid[0])
    
    if any(len(row) != cols for row in grid):
        logger.error("Grid validation failed: Not all rows have the same number of columns.")
        raise ValueError("All grid rows must have the same number of cells.")
        
    grid_json = json.dumps(grid)
    now = datetime.now(timezone.utc).isoformat()
    
    logger.debug(f"Saving map '{name}' ({cols}x{rows})")
    
    try:
        with get_connection() as conn:
            conn.execute("""
                INSERT INTO maps (name, rows, cols, grid_json, robot_x, robot_y, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                ON CONFLICT(name) DO UPDATE SET
                    rows=excluded.rows,
                    cols=excluded.cols,
                    grid_json=excluded.grid_json,
                    robot_x=excluded.robot_x,
                    robot_y=excluded.robot_y,
                    updated_at=excluded.updated_at
            """, (name, rows, cols, grid_json, robot_x, robot_y, now, now))
        logger.info(f"Map '{name}' saved successfully.")
    except Exception as e:
        logger.error(f"Database error while saving map '{name}': {e}")
        raise

def list_maps():
    logger.debug("Fetching list of maps from database.")
    try:
        with get_connection() as conn:
            cursor = conn.execute("SELECT * FROM maps ORDER BY updated_at DESC")
            maps = [dict(row) for row in cursor.fetchall()]
            logger.info(f"Retrieved {len(maps)} maps from database.")
            return maps
    except Exception as e:
        logger.error(f"Failed to fetch maps: {e}")
        return []

def delete_map(name):
    logger.info(f"Attempting to delete map '{name}'.")
    try:
        with get_connection() as conn:
            conn.execute("DELETE FROM maps WHERE name = ?", (name,))
        logger.info(f"Map '{name}' deleted successfully.")
    except Exception as e:
        logger.error(f"Failed to delete map '{name}': {e}")