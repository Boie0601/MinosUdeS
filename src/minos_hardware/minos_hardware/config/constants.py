import math

# ---- Robot geometry ----
DISTANCE_ENTRE_ROUES = 0.334  # m
RAYON_ROUE = 0.04931  # m

# ---- Conversion factors ----
RAD_S_TO_RPM = 60 / (2 * math.pi)

# ---- Motors Direction ----
LEFT_MOTOR_DIRECTION = -1
RIGHT_MOTOR_DIRECTION = 1

# ---- Motors Params ----
POLE_PAIRS = 14.0
GEAR_RATIO = 6.0

# ---- Runtime linear speed limits ----
MIN_LINEAR_SPEED_LIMIT = 0.05  # m/s; Nav2 uses zero to mean no speed limit
MAX_LINEAR_SPEED_LIMIT = 0.5  # m/s; matches Nav2's FollowPath.desired_linear_vel

# ---- Drive IDs ----
DRIVE_RIGHT_ID = 1
DRIVE_LEFT_ID = 2
DRIVE_BASE_ID = 0x2900

LEFT_CAN_ID = DRIVE_BASE_ID + DRIVE_LEFT_ID
RIGHT_CAN_ID = DRIVE_BASE_ID + DRIVE_RIGHT_ID

# ---- CAN configuration ----
CHANNEL = "can0"
CAN_PACKET_SET_RPM = 3