"""Shared constants and direction helpers for the frontier controller."""

# Network
TCP_HOST = "0.0.0.0"
TCP_PORT = 7777
HTTP_HOST = "0.0.0.0"
HTTP_PORT = 8888
ROBOT_IDS = [1, 2, 3]
HELLO_TIMEOUT_S = 10.0

GRID_N = 16

# Real-robot wall classification thresholds (metres)
FRONT_WALL_MAX_M = 0.120
SIDE_WALL_MAX_M = 0.120

# Planner coordination
FRONTIER_CLAIM_TTL_S = 4.0
RESERVATION_TTL_S = 2.5
CONFLICT_COOLDOWN_S = 4.0
DISPATCH_PERIOD_S = 0.05

# Directions
N, E, S, W = 0, 1, 2, 3
DIRS = (N, E, S, W)
DIR_TO_CHAR = {N: "N", E: "E", S: "S", W: "W"}
CHAR_TO_DIR = {"N": N, "E": E, "S": S, "W": W}
ROW_DELTA = {N: +1, E: 0, S: -1, W: 0}
COL_DELTA = {N: 0, E: +1, S: 0, W: -1}

# Visualisation
VISIT_COLOR_LOW = (230, 245, 255)
VISIT_COLOR_HIGH = (122, 207, 255)
VISIT_COLOR_MAX = 8

# Command classification
TURN_ONLY_CMDS = {"LEFT", "RIGHT", "AROUND", "SETPOSE"}
