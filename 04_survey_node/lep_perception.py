"""Зрение и геометрия: камера, ArUco, изоляторы, табличка."""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lep_common import tower_spec as TS  # noqa: E402

# Цветовые пороги (HSV OpenCV: H 0..179, S/V 0..255)
BLUE_H = (100, 130)
BLUE_S_MIN = 120
BLUE_V_MIN = 50

RED_H_LOW = 6          # красный: H <= 6 или H >= 170
RED_H_HIGH = 170
BROWN_H = (7, 30)
SAT_MIN = 110          # минимальная насыщенность «цветных» изоляторов
COLOR_V_MIN = 40

BLACK_V_MAX = 75       # чёрный: тёмный и почти без насыщенности
BLACK_S_MAX = 95

COLORS = TS.COLOR_NAMES  # ("black", "brown", "red")


def color_masks(bgr: np.ndarray) -> Dict[str, np.ndarray]:
    """Бинарные маски (uint8 0/255) для black/brown/red/blue."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[..., 0], hsv[..., 1], hsv[..., 2]
    sat_ok = (s >= SAT_MIN) & (v >= COLOR_V_MIN)
    red = sat_ok & ((h <= RED_H_LOW) | (h >= RED_H_HIGH))
    brown = sat_ok & (h >= BROWN_H[0]) & (h <= BROWN_H[1])
    black = (v <= BLACK_V_MAX) & (s <= BLACK_S_MAX)
    blue = (h >= BLUE_H[0]) & (h <= BLUE_H[1]) & (s >= BLUE_S_MIN) & (v >= BLUE_V_MIN)
    return {
        "black": black.astype(np.uint8) * 255,
        "brown": brown.astype(np.uint8) * 255,
        "red": red.astype(np.uint8) * 255,
        "blue": blue.astype(np.uint8) * 255,
    }


# Камера
@dataclass
class CameraView:
    """Камера с известной позой. T_map_cam - оптическая СК камеры (z вперёд, x вправо, y вниз) в map."""

    K: np.ndarray
    T_map_cam: np.ndarray
    width: int
    height: int

    @property
    def origin(self) -> np.ndarray:
        return self.T_map_cam[:3, 3]

    @property
    def R(self) -> np.ndarray:
        return self.T_map_cam[:3, :3]

    @property
    def fx(self) -> float:
        return float(self.K[0, 0])

    def project(self, p) -> Optional[Tuple[float, float, float]]:
        pc = self.R.T @ (np.asarray(p, dtype=float) - self.origin)
        if pc[2] <= 0.05:
            return None
        u = self.K[0, 0] * pc[0] / pc[2] + self.K[0, 2]
        v = self.K[1, 1] * pc[1] / pc[2] + self.K[1, 2]
        return float(u), float(v), float(pc[2])

    def ray(self, u: float, v: float) -> Tuple[np.ndarray, np.ndarray]:
        d = np.array([(u - self.K[0, 2]) / self.K[0, 0], (v - self.K[1, 2]) / self.K[1, 1], 1.0])
        d = self.R @ d
        return self.origin, d / np.linalg.norm(d)

    def intersect_plane_z(self, u: float, v: float, z: float) -> Optional[np.ndarray]:
        o, d = self.ray(u, v)
        if abs(d[2]) < 1e-6:
            return None
        t = (z - o[2]) / d[2]
        if t <= 0:
            return None
        return o + t * d

    def point_at_depth(self, u: float, v: float, depth: float) -> np.ndarray:
        pc = np.array([(u - self.K[0, 2]) / self.K[0, 0] * depth,
                       (v - self.K[1, 2]) / self.K[1, 1] * depth, depth])
        return self.origin + self.R @ pc

    def in_image(self, u: float, v: float, margin: float = 0.0) -> bool:
        return margin <= u < self.width - margin and margin <= v < self.height - margin


# Преобразование «корпусная» СК камеры (x вперёд, y влево, z вверх) -> оптическая
_BODY_TO_OPTICAL = np.array([[0.0, 0.0, 1.0],
                             [-1.0, 0.0, 0.0],
                             [0.0, -1.0, 0.0]])


def ensure_optical(T: np.ndarray, expected_forward: np.ndarray) -> Tuple[np.ndarray, str]:
    """Проверка соглашения осей кадра камеры.

    По стеку Clover2 кадр *_camera_link - оптический (z вперёд). На случай иной
    конфигурации сверяем направление взгляда с ожидаемым (вниз для нижней камеры,
    по курсу дрона - для передней) и при необходимости пересчитываем из корпусной СК.
    """
    ef = np.asarray(expected_forward, dtype=float)
    ef = ef / np.linalg.norm(ef)
    z_col = T[:3, 2]
    if float(z_col @ ef) > 0.6:
        return T, "optical"
    x_col = T[:3, 0]
    if float(x_col @ ef) > 0.6:
        T2 = T.copy()
        T2[:3, :3] = T[:3, :3] @ _BODY_TO_OPTICAL
        return T2, "body->optical"
    return T, "unverified"


# ArUco
_ARUCO_DETECTOR = None


def detect_marker_quads(bgr: np.ndarray, dictionary: str = "DICT_4X4_1000") -> List[np.ndarray]:
    """Углы найденных ArUco-маркеров (список массивов 4x2) - для маскирования."""
    global _ARUCO_DETECTOR
    aruco = cv2.aruco
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    if _ARUCO_DETECTOR is None:
        d = aruco.getPredefinedDictionary(getattr(aruco, dictionary))
        if hasattr(aruco, "ArucoDetector"):
            params = aruco.DetectorParameters()
            params.cornerRefinementMethod = aruco.CORNER_REFINE_NONE
            _ARUCO_DETECTOR = ("new", aruco.ArucoDetector(d, params))
        else:
            _ARUCO_DETECTOR = ("old", (d, aruco.DetectorParameters_create()))
    kind, obj = _ARUCO_DETECTOR
    if kind == "new":
        corners, ids, _ = obj.detectMarkers(gray)
    else:
        corners, ids, _ = aruco.detectMarkers(gray, obj[0], parameters=obj[1])
    return [c.reshape(4, 2) for c in corners] if ids is not None else []


def marker_mask(shape, quads: Sequence[np.ndarray], scale: float = 1.45) -> np.ndarray:
    m = np.zeros(shape[:2], np.uint8)
    for q in quads:
        c = q.mean(axis=0)
        cv2.fillConvexPoly(m, np.round(c + (q - c) * scale).astype(np.int32), 255)
    return m


# Вспомогательное: связные компоненты нужного размера
@dataclass
class Blob:
    cx: float
    cy: float
    area: float
    x: int
    y: int
    w: int
    h: int
    touches_border: bool = False


def _blobs(mask: np.ndarray, open_k: int, min_area: float, max_area: float) -> List[Blob]:
    if open_k >= 2:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_k, open_k))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    H, W = mask.shape[:2]
    out = []
    for i in range(1, n):
        x, y, w, h, a = stats[i]
        if a < min_area or a > max_area:
            continue
        out.append(Blob(float(cents[i][0]), float(cents[i][1]), float(a), int(x), int(y), int(w), int(h),
                        x <= 1 or y <= 1 or x + w >= W - 1 or y + h >= H - 1))
    return out


# Нижняя камера: верхние изоляторы -> «точки»
@dataclass
class Dot:
    x: float
    y: float
    color: str
    area: float
    expected_area: float


def known_marker_mask(cam: CameraView, markers_xy: Sequence[Tuple[float, float]], half: float = 0.21,
                      shape=None) -> np.ndarray:
    """Маска «чёрных квадратов» маркеров по КАРТЕ маркеров и позе камеры.

    Карта маркеров известна заранее (это та же карта, по которой летит дрон), поэтому чёрные
    клетки маркеров можно исключить из поиска чёрных изоляторов, даже если маркер частично
    закрыт опорой и детектор ArUco его не нашёл. half = 0.18 (полусторона) + 0.03 запас.
    """
    h, w = (shape[0], shape[1]) if shape is not None else (cam.height, cam.width)
    m = np.zeros((h, w), np.uint8)
    o = cam.origin
    reach = 1.6 * abs(o[2]) + 1.0
    for mx, my in markers_xy:
        if abs(mx - o[0]) > reach or abs(my - o[1]) > reach:
            continue
        pts = []
        for dx, dy in ((-half, -half), (half, -half), (half, half), (-half, half)):
            r = cam.project((mx + dx, my + dy, 0.0))
            if r is None:
                pts = []
                break
            pts.append((r[0], r[1]))
        if pts:
            cv2.fillConvexPoly(m, np.round(np.array(pts)).astype(np.int32), 255)
    return m


def detect_top_dots(bgr: np.ndarray, cam: CameraView, quads: Optional[Sequence[np.ndarray]] = None,
                    plane_z: float = TS.DOT_PLANE_Z, border: int = 6,
                    markers_xy: Optional[Sequence[Tuple[float, float]]] = None,
                    include_black: bool = True) -> List[Dot]:
    """Находит верхние изоляторы (чёрные/коричневые/красные «кружки» диаметром 0.10 м).

    Положение пересчитывается в плоскость z=plane_z (верхняя часть изолятора) по позе камеры.
    markers_xy - координаты центров маркеров карты (для маскирования их чёрных клеток).
    """
    masks = color_masks(bgr)
    H, W = bgr.shape[:2]
    if quads is None:
        quads = detect_marker_quads(bgr)
    mm = marker_mask(bgr.shape, quads)
    if markers_xy:
        mm = cv2.bitwise_or(mm, known_marker_mask(cam, markers_xy, shape=bgr.shape))

    dz = cam.origin[2] - plane_z
    if dz <= 0.3:
        return []
    px_per_m = cam.fx / dz
    d_px = TS.INSULATOR_DIAMETER * px_per_m
    a0 = math.pi * (d_px / 2.0) ** 2
    open_k = max(2, int(round(0.22 * d_px)))

    dots: List[Dot] = []
    # Чёрные клетки ArUco дают много ложных точек, поэтому чёрный можно отключить.
    for color in (COLORS if include_black else ("brown", "red")):
        m = masks[color].copy()
        if color == "black":
            m[mm > 0] = 0
        m[:border, :] = 0
        m[-border:, :] = 0
        m[:, :border] = 0
        m[:, -border:] = 0
        # чёрные клетки маркеров мельче изоляторов: для чёрного поднимаю нижний порог площади
        min_area = 0.70 * a0 if color == "black" else 0.18 * a0
        for b in _blobs(m, open_k, min_area, 2.4 * a0):
            if b.touches_border:
                continue
            aspect = b.w / max(1.0, b.h)
            if aspect > 2.0 or aspect < 0.5:
                continue
            fill = b.area / max(1.0, b.w * b.h)
            if fill < 0.45 or fill > 0.90:      # диск, а не рамка/тонкая линия или квадратная клетка маркера
                continue
            p = cam.intersect_plane_z(b.cx, b.cy, plane_z)
            if p is None:
                continue
            dots.append(Dot(float(p[0]), float(p[1]), color, b.area, a0))
    return dots


# Передняя камера: табличка и изоляторы
@dataclass
class PlateResult:
    visible: bool
    blue_px: float = 0.0
    expected_px: float = 0.0
    uv: Optional[Tuple[float, float]] = None
    width_px: float = 0.0
    centre_xy: Optional[Tuple[float, float]] = None   # оценка центра основания опоры по табличке
    surface_xy: Optional[Tuple[float, float]] = None  # точка на синей поверхности (центр таблички)


def _roi(cam: CameraView, u: float, v: float, half_u: float, half_v: float):
    x0 = int(max(0, math.floor(u - half_u)))
    x1 = int(min(cam.width, math.ceil(u + half_u)))
    y0 = int(max(0, math.floor(v - half_v)))
    y1 = int(min(cam.height, math.ceil(v + half_v)))
    return x0, y0, x1, y1


def find_plate(bgr: np.ndarray, cam: CameraView, centre_xy: Tuple[float, float],
               face_dir: Tuple[float, float], masks: Optional[Dict[str, np.ndarray]] = None) -> PlateResult:
    """Видна ли синяя табличка у опоры (центр centre_xy), если её лицо смотрит в face_dir.

    Ищем синее пятно в окрестности ожидаемой проекции таблички. Если лицо опоры
    направлено в другую сторону, синего пятна не будет (с тыла табличка серая).
    """
    masks = masks or color_masks(bgr)
    fx_, fy_ = face_dir
    plate_x = TS.plate_front_distance()
    P = np.array([centre_xy[0] + fx_ * plate_x, centre_xy[1] + fy_ * plate_x, TS.PLATE_CENTER_Z])
    pr = cam.project(P)
    if pr is None:
        return PlateResult(False)
    u, v, depth = pr
    scale = cam.fx / depth
    exp_w = TS.PLATE_SIZE * scale
    expected = exp_w * exp_w
    # окно поиска: +/-1.0 м вокруг ожидаемого центра (кандидат от таблички может быть неточным)
    x0, y0, x1, y1 = _roi(cam, u, v, 1.0 * scale + exp_w / 2, 1.0 * scale + exp_w / 2)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return PlateResult(False, expected_px=expected)
    sub = masks["blue"][y0:y1, x0:x1]
    blobs = _blobs(sub, max(2, int(0.1 * exp_w)), 0.05 * expected, 3.0 * expected)
    if not blobs:
        return PlateResult(False, expected_px=expected)
    b = max(blobs, key=lambda q: q.area)
    # размеры пятна должны соответствовать табличке на этой дистанции (0.5..1.7 от ожидаемых)
    ok_size = 0.5 * exp_w <= b.w <= 1.7 * exp_w and 0.5 * exp_w <= b.h <= 1.7 * exp_w
    visible = ok_size and b.area >= 0.30 * expected
    res = PlateResult(visible, blue_px=b.area, expected_px=expected)
    if visible:
        bu, bv = b.cx + x0, b.cy + y0
        depth_est = cam.fx * TS.PLATE_SIZE / max(b.w, 1.0)
        S = cam.point_at_depth(bu, bv, depth_est)
        res.uv = (bu, bv)
        res.width_px = float(b.w)
        res.surface_xy = (float(S[0]), float(S[1]))
        res.centre_xy = (float(S[0] - fx_ * plate_x), float(S[1] - fy_ * plate_x))
    return res


@dataclass
class PlateDetection:
    """Синяя табличка, найденная по всему кадру (без известного центра опоры)."""
    x: float
    y: float
    face: Tuple[float, float]
    score: float
    uv: Tuple[float, float]


def find_plates_full(bgr: np.ndarray, cam: CameraView, min_area: float = 12.0) -> List[PlateDetection]:
    """Ищет синие таблички по всему кадру и оценивает центр опоры по размеру таблички."""
    masks = color_masks(bgr)
    out: List[PlateDetection] = []
    for b in _blobs(masks["blue"], 2, min_area, 20000):
        if b.touches_border or b.w < 4 or b.h < 4:
            continue
        fill = b.area / max(1.0, b.w * b.h)
        aspect = b.w / max(1.0, b.h)
        if fill < 0.35 or aspect < 0.35 or aspect > 2.8:
            continue
        depth = cam.fx * TS.PLATE_SIZE / max(float(max(b.w, b.h)), 1.0)
        S = cam.point_at_depth(b.cx, b.cy, depth)
        if abs(float(S[2]) - TS.PLATE_CENTER_Z) > 0.8:
            continue
        nx, ny = float(cam.origin[0] - S[0]), float(cam.origin[1] - S[1])
        n = math.hypot(nx, ny)
        if n < 1e-3:
            continue
        face = (nx / n, ny / n)
        plate_x = TS.plate_front_distance()
        x = float(S[0] - face[0] * plate_x)
        y = float(S[1] - face[1] * plate_x)
        out.append(PlateDetection(x, y, face, float(b.area), (b.cx, b.cy)))
    return out


@dataclass
class SlotObservation:
    number: int
    color: Optional[str]
    areas: Dict[str, float] = field(default_factory=dict)
    expected_area: float = 0.0
    confidence: float = 0.0
    uv: Optional[Tuple[float, float]] = None


# Эффективная площадь силуэта изолятора ~ 60% от 0.10x0.15 м
_INS_SILHOUETTE = 0.60 * TS.INSULATOR_DIAMETER * TS.INSULATOR_LENGTH


def classify_slots(bgr: np.ndarray, cam: CameraView, centre_xy: Tuple[float, float],
                   face_dir: Tuple[float, float], masks: Optional[Dict[str, np.ndarray]] = None
                   ) -> Dict[int, SlotObservation]:
    """Цвет каждого из четырёх изоляторов; нумерация по лицевой стороне face_dir."""
    masks = masks or color_masks(bgr)
    yaw = math.atan2(face_dir[1], face_dir[0])
    out: Dict[int, SlotObservation] = {}
    for n in TS.INSULATOR_NUMBERS:
        cx, cy, cz = TS.insulator_center_local(n)
        P = TS.tower_to_world(centre_xy[0], centre_xy[1], yaw, (cx, cy, cz))
        pr = cam.project(P)
        if pr is None:
            out[n] = SlotObservation(n, None)
            continue
        u, v, depth = pr
        scale = cam.fx / depth
        d_px = TS.INSULATOR_DIAMETER * scale
        exp_area = _INS_SILHOUETTE * scale * scale
        x0, y0, x1, y1 = _roi(cam, u, v, 0.11 * scale + 2, 0.13 * scale + 2)
        obs = SlotObservation(n, None, expected_area=exp_area, uv=(u, v))
        if x1 - x0 < 4 or y1 - y0 < 4:
            out[n] = obs
            continue
        open_k = max(2, int(round(0.30 * d_px)))
        for color in COLORS:
            sub = masks[color][y0:y1, x0:x1]
            best = 0.0
            for b in _blobs(sub, open_k, 0.15 * exp_area, 3.0 * exp_area):
                asp = b.w / max(1.0, b.h)
                if asp < 0.30 or asp > 1.9:     # отсекает плоские клетки далёких маркеров
                    continue
                best = max(best, b.area)
            obs.areas[color] = best
        total = sum(obs.areas.values())
        if total > 0:
            col = max(obs.areas, key=obs.areas.get)
            if obs.areas[col] >= 0.25 * exp_area:
                obs.color = col
                obs.confidence = obs.areas[col] / total * min(1.0, obs.areas[col] / exp_area)
        out[n] = obs
    return out
