"""Geometry shared by the T-junction scene and its GPS route."""
from math import cos, pi, radians, sin

START_X = -10.0
ROAD_WIDTH = 7.2
LANE_OFFSET = ROAD_WIDTH / 4
RIGHT_LANE_Y = -LANE_OFFSET
PASSING_LANE_Y = LANE_OFFSET - 0.25
JUNCTION_X = 37.5
TURN_START = JUNCTION_X - 5.0
STOP_HOLD_X = TURN_START - 0.5
STOP_LINE_X = STOP_HOLD_X + 1.35
STOP_XY = (STOP_HOLD_X + 1.55, -4.02)
SMALL_OBSTACLE_XY = (13.0, RIGHT_LANE_Y)
WALL_DISTANCE = 17.0
LEFT_BOX_DISTANCE = 15.5
OBSTACLE_BOX_SIZE = (1.30, 1.26, 1.12)

TURN_DIRECTIONS = {"left": 1, "right": -1}


def branch(direction, distance):
    return JUNCTION_X, TURN_DIRECTIONS[direction] * distance


def branch_yaw(direction):
    return TURN_DIRECTIONS[direction] * pi / 2


def mission_waypoints(direction):
    side = TURN_DIRECTIONS[direction]
    exit_x = JUNCTION_X + side * LANE_OFFSET
    radius = exit_x - TURN_START
    arc = tuple(
        (TURN_START + radius * sin(radians(angle)),
         RIGHT_LANE_Y + side * radius * (1 - cos(radians(angle))), 0.24)
        for angle in (30, 60, 90)
    )
    return ((TURN_START, RIGHT_LANE_Y, 0.23), *arc, (exit_x, side * (WALL_DISTANCE + 1), 0.22))


LIDAR_OFFSET = 1.04 - .151427


def finish_box(direction):
    """Track coordinates and axis-aligned footprint after the SDF rotation."""
    if direction == "left":
        length, width, _ = OBSTACLE_BOX_SIZE
        return JUNCTION_X + LANE_OFFSET, LEFT_BOX_DISTANCE, width, length
    return JUNCTION_X, -WALL_DISTANCE, ROAD_WIDTH + .5, .65
