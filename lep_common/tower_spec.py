"""Размеры макета и локальная система координат опоры.

X - нормаль лицевой грани, Y - вдоль траверсы, Z - вверх.
Номера изоляторов: 1 верхний правый, 2 верхний левый, 3 нижний левый, 4 нижний правый.
"""

import math

# Корпус опоры
TOWER_HEIGHT = 1.5          # м
BASE_HALF = 0.30            # половина стороны основания (основание 0.6 x 0.6)
TOP_HALF = 0.10             # половина стороны верхнего сечения (0.2 x 0.2)

# Уровни горизонтальных связей (кольца). Между соседними уровнями - секция
# решётки с диагональными раскосами на каждой из 4 граней (секций: 5).
LEVELS = (0.03, 0.30, 0.60, 0.90, 1.20, 1.50)

# Траверсы (консоли)
ARM_TIER_Z = {"upper": 1.2, "lower": 0.9}   # высота ярусов траверс
ARM_TIP = 0.60              # расстояние от оси до внешнего конца консоли
#                             => расстояние между внешними концами = 1.2 м
HOOK_DROP = 0.025           # изолятор крепится на 2.5 см ниже яруса

# Изолятор
INSULATOR_LENGTH = 0.15
INSULATOR_DIAMETER = 0.10

# Табличка
PLATE_SIZE = 0.20
PLATE_THICK = 0.010
PLATE_GAP = 0.0125          # зазор между плоскостью грани и тыльной стороной
PLATE_CENTER_Z = 0.60
BLUE_FILM = 0.0006          # толщина синего слоя на лицевой стороне

FACE_TILT = math.atan2(BASE_HALF - TOP_HALF, TOWER_HEIGHT)  # наклон грани, рад


def half_width(z: float) -> float:
    """Половина стороны сечения корпуса на высоте z."""
    return BASE_HALF + (TOP_HALF - BASE_HALF) * (z / TOWER_HEIGHT)


def plate_center_local():
    """Центр коробки таблички в локальной СК опоры (x, z); y = 0.

    Табличка параллельна наклонной грани; центр по высоте ровно 0.6 м.
    """
    off = PLATE_GAP + PLATE_THICK / 2.0
    z_contact = PLATE_CENTER_Z - off * math.sin(FACE_TILT)
    x = half_width(z_contact) + off * math.cos(FACE_TILT)
    return x, PLATE_CENTER_Z


def plate_front_distance() -> float:
    """Горизонтальное расстояние от центра основания до синей поверхности."""
    x, _ = plate_center_local()
    return x + (PLATE_THICK / 2.0 + BLUE_FILM) * math.cos(FACE_TILT)


# Слоты изоляторов
# номер -> (знак локальной оси Y, ярус)
INSULATOR_SLOTS = {
    1: (+1, "upper"),
    2: (-1, "upper"),
    3: (-1, "lower"),
    4: (+1, "lower"),
}
INSULATOR_NUMBERS = (1, 2, 3, 4)


def insulator_top_local(number: int):
    """Точка подвеса изолятора (верх), локальные координаты опоры."""
    sign, tier = INSULATOR_SLOTS[number]
    return (0.0, sign * ARM_TIP, ARM_TIER_Z[tier] - HOOK_DROP)


def insulator_center_local(number: int):
    x, y, z = insulator_top_local(number)
    return (x, y, z - INSULATOR_LENGTH / 2.0)


def insulator_bottom_local(number: int):
    """Нижний конец изолятора - сюда крепится провод."""
    x, y, z = insulator_top_local(number)
    return (x, y, z - INSULATOR_LENGTH)


# Высота верхней поверхности верхних изоляторов (для поиска сверху)
DOT_PLANE_Z = ARM_TIER_Z["upper"] - HOOK_DROP - 0.026

# Цвета и состояния
COLORS = {
    # RGB в линейной шкале Gazebo (0..1)
    "black": (0.02, 0.02, 0.02),
    "brown": (0.55, 0.27, 0.06),
    "red": (0.90, 0.04, 0.04),
}
COLOR_NAMES = tuple(COLORS.keys())

STATE_BY_COLOR = {
    "black": "serviceable",   # Исправен
    "brown": "worn",          # Износ
    "red": "defective",       # Дефект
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
    """Преобразование точки из локальной СК опоры в мировую (map)."""
    lx, ly, lz = local
    c, s = math.cos(face_yaw), math.sin(face_yaw)
    return (cx + c * lx - s * ly, cy + s * lx + c * ly, lz)
