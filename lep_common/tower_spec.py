import math

TOWER_HEIGHT = 1.5
BASE_HALF = 0.30
TOP_HALF = 0.10

LEVELS = (0.03, 0.30, 0.60, 0.90, 1.20, 1.50)

ARM_TIER_Z = {"upper": 1.2, "lower": 0.9}
ARM_TIP = 0.60
HOOK_DROP = 0.025

INSULATOR_LENGTH = 0.15
INSULATOR_DIAMETER = 0.10

PLATE_SIZE = 0.20
PLATE_THICK = 0.010
PLATE_GAP = 0.0125
PLATE_CENTER_Z = 0.60
BLUE_FILM = 0.0006

FACE_TILT = math.atan2(BASE_HALF - TOP_HALF, TOWER_HEIGHT)

def half_width(z: float) -> float:
    return BASE_HALF + (TOP_HALF - BASE_HALF) * (z / TOWER_HEIGHT)

def plate_center_local():
    off = PLATE_GAP + PLATE_THICK / 2.0
    z_contact = PLATE_CENTER_Z - off * math.sin(FACE_TILT)
    x = half_width(z_contact) + off * math.cos(FACE_TILT)
    return x, PLATE_CENTER_Z

def plate_front_distance() -> float:
    x, _ = plate_center_local()
    return x + (PLATE_THICK / 2.0 + BLUE_FILM) * math.cos(FACE_TILT)

INSULATOR_SLOTS = {
    1: (+1, "upper"),
    2: (-1, "upper"),
    3: (-1, "lower"),
    4: (+1, "lower"),
}
INSULATOR_NUMBERS = (1, 2, 3, 4)

def insulator_top_local(number: int):
    sign, tier = INSULATOR_SLOTS[number]
    return (0.0, sign * ARM_TIP, ARM_TIER_Z[tier] - HOOK_DROP)

def insulator_center_local(number: int):
    x, y, z = insulator_top_local(number)
    return (x, y, z - INSULATOR_LENGTH / 2.0)

def insulator_bottom_local(number: int):
    x, y, z = insulator_top_local(number)
    return (x, y, z - INSULATOR_LENGTH)

DOT_PLANE_Z = ARM_TIER_Z["upper"] - HOOK_DROP - 0.026

COLORS = {
    "black": (0.02, 0.02, 0.02),
    "brown": (0.55, 0.27, 0.06),
    "red": (0.90, 0.04, 0.04),
}
COLOR_NAMES = tuple(COLORS.keys())

STATE_BY_COLOR = {
    "black": "serviceable",
    "brown": "worn",
    "red": "defective",
}
STATE_RU = {
    "serviceable": "Исправен",
    "worn": "Износ",
    "defective": "Дефект",
    "unknown": "Не определено",
}

BLUE_RGB = (0.0, 0.12, 1.0)
STEEL_RGB = (0.62, 0.64, 0.66)
STEEL_DARK_RGB = (0.46, 0.48, 0.50)
WIRE_RGB = (0.32, 0.32, 0.34)
WIRE_RADIUS = 0.008
GRAY_PLATE_RGB = (0.55, 0.56, 0.58)

def tower_to_world(cx, cy, face_yaw, local):
    lx, ly, lz = local
    c, s = math.cos(face_yaw), math.sin(face_yaw)
    return (cx + c * lx - s * ly, cy + s * lx + c * ly, lz)
