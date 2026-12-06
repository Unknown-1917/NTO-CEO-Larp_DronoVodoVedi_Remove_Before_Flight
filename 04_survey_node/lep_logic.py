"""Логика объединения наблюдений (без ROS): точки → опоры, голосование по изоляторам, точки обзора."""

from __future__ import annotations

import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lep_common import tower_spec as TS  # noqa: E402

ARM_SEPARATION = 2 * TS.ARM_TIP        # расстояние между верхними изоляторами одной опоры = 1.2 м
PAIR_TOLERANCE = 0.18
DOT_MERGE_RADIUS = 0.15


# --------------------------------------------------------------------------- #
# Накопление «точек» (верхних изоляторов), видимых сверху
# --------------------------------------------------------------------------- #
@dataclass
class DotCluster:
    x: float
    y: float
    n: int = 1
    votes: Dict[str, float] = field(default_factory=dict)

    def add(self, x, y, color, weight=1.0):
        self.x = (self.x * self.n + x) / (self.n + 1)
        self.y = (self.y * self.n + y) / (self.n + 1)
        self.n += 1
        self.votes[color] = self.votes.get(color, 0.0) + weight

    @property
    def color(self) -> str:
        return max(self.votes, key=self.votes.get)


class DotMap:
    def __init__(self, merge_radius: float = DOT_MERGE_RADIUS):
        self.r = merge_radius
        self.clusters: List[DotCluster] = []

    def add_dots(self, dots) -> None:
        for d in dots:
            best, bd = None, self.r
            for c in self.clusters:
                dist = math.hypot(c.x - d.x, c.y - d.y)
                if dist < bd:
                    best, bd = c, dist
            if best is None:
                self.clusters.append(DotCluster(d.x, d.y, 1, {d.color: 1.0}))
            else:
                best.add(d.x, d.y, d.color)


@dataclass
class TowerHypothesis:
    x: float
    y: float
    axis: Tuple[float, float]          # единичный вектор вдоль траверсы (между точками)
    score: int                         # число наблюдений обеих точек
    colors: Tuple[str, str]

    @property
    def normals(self) -> Tuple[Tuple[float, float], Tuple[float, float]]:
        a = self.axis
        return (-a[1], a[0]), (a[1], -a[0])


def find_towers(clusters: Sequence[DotCluster], min_obs: int = 1) -> List[TowerHypothesis]:
    """Пары точек на расстоянии ≈1.2 м -> опоры. Каждая точка используется один раз."""
    pairs = []
    cl = [c for c in clusters if c.n >= min_obs]
    for i in range(len(cl)):
        for j in range(i + 1, len(cl)):
            d = math.hypot(cl[i].x - cl[j].x, cl[i].y - cl[j].y)
            err = abs(d - ARM_SEPARATION)
            if err <= PAIR_TOLERANCE:
                pairs.append((err, i, j))
    pairs.sort()
    used = set()
    out: List[TowerHypothesis] = []
    for err, i, j in pairs:
        if i in used or j in used:
            continue
        used.update((i, j))
        a, b = cl[i], cl[j]
        d = math.hypot(b.x - a.x, b.y - a.y)
        axis = ((b.x - a.x) / d, (b.y - a.y) / d)
        out.append(TowerHypothesis((a.x + b.x) / 2, (a.y + b.y) / 2, axis, a.n + b.n, (a.color, b.color)))
    return out


def lonely_dots(clusters: Sequence[DotCluster], towers: Sequence[TowerHypothesis], radius: float = 0.9
                ) -> List[DotCluster]:
    res = []
    for c in clusters:
        if not any(math.hypot(c.x - t.x, c.y - t.y) < radius for t in towers):
            res.append(c)
    return res


# --------------------------------------------------------------------------- #
# Маршрут обзора сверху
# --------------------------------------------------------------------------- #
def grid_waypoints(x0: float, x1: float, y0: float, y1: float, spacing: float,
                   shifted: bool = False, start: Tuple[float, float] = (0.0, 0.0)) -> List[Tuple[float, float]]:
    """Точки съёмки («змейка» по столбцам, начиная с ближайшего к старту).

    Область делится на ячейки не больше `spacing`; съёмка — над центром ячейки
    (shifted=True — над углами ячеек: те же точки, сдвинутые на полшага, другой параллакс).
    """
    nx = max(1, math.ceil((x1 - x0) / spacing))
    ny = max(1, math.ceil((y1 - y0) / spacing))
    dx, dy = (x1 - x0) / nx, (y1 - y0) / ny
    if shifted:
        xs = [min(x1, x0 + i * dx) for i in range(nx + 1)]
        ys = [min(y1, y0 + j * dy) for j in range(ny + 1)]
    else:
        xs = [x0 + (i + 0.5) * dx for i in range(nx)]
        ys = [y0 + (j + 0.5) * dy for j in range(ny)]
    if abs(xs[-1] - start[0]) < abs(xs[0] - start[0]):
        xs.reverse()
    pts = []
    order = ys if abs(ys[0] - start[1]) <= abs(ys[-1] - start[1]) else list(reversed(ys))
    for k, x in enumerate(xs):
        col = order if k % 2 == 0 else list(reversed(order))
        pts.extend((x, y) for y in col)
    return pts


# --------------------------------------------------------------------------- #
# Уточнение ориентации по линии опор
# --------------------------------------------------------------------------- #
def line_direction(centres: Sequence[Tuple[float, float]]) -> Optional[Tuple[float, float]]:
    """Направление линии опор (ось провисания проводов). Нужны ≥2 опоры."""
    if len(centres) < 2:
        return None
    P = np.array(centres, dtype=float)
    P -= P.mean(axis=0)
    _, _, vt = np.linalg.svd(P)
    d = vt[0]
    return float(d[0]), float(d[1])


def refine_normal(hyp_normal: Tuple[float, float], line_dir: Optional[Tuple[float, float]],
                  max_angle_deg: float = 14.0) -> Tuple[float, float]:
    """Нормаль грани: по траверсе (±перпендикуляр) и, если согласуется, по линии опор."""
    if line_dir is None:
        return hyp_normal
    ld = np.array(line_dir)
    hn = np.array(hyp_normal)
    sgn = 1.0 if float(ld @ hn) >= 0 else -1.0
    cand = sgn * ld
    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(cand @ hn)))))
    if ang <= max_angle_deg:
        # усредняем: линия длинная и точнее, но даём вес и траверсе
        v = 0.75 * cand + 0.25 * hn
        v /= np.linalg.norm(v)
        return float(v[0]), float(v[1])
    return hyp_normal


# --------------------------------------------------------------------------- #
# Точки обзора передней камеры
# --------------------------------------------------------------------------- #
VIEW_DIST_NOMINAL = 1.20     # от оси опоры до камеры, м
VIEW_DIST_MIN = 0.95
NEIGHBOUR_MARGIN = 0.90      # минимальное расстояние от точки обзора до соседней опоры, м


def viewpoint(centre: Tuple[float, float], normal: Tuple[float, float], side: int,
              others: Sequence[Tuple[float, float]]) -> Tuple[float, float, float]:
    """Точка обзора с стороны side*normal: (x, y, yaw — на опору).

    Расстояние D выбирается так, чтобы соседняя опора на этой стороне оставалась дальше
    NEIGHBOUR_MARGIN (D = clamp(gap − margin, 0.95, 1.2)).
    """
    n = (side * normal[0], side * normal[1])
    D = VIEW_DIST_NOMINAL
    for ox, oy in others:
        vx, vy = ox - centre[0], oy - centre[1]
        along = vx * n[0] + vy * n[1]
        lateral = abs(-vx * n[1] + vy * n[0])
        if along > 0 and lateral < 0.8:
            D = min(D, along - NEIGHBOUR_MARGIN)
    D = max(VIEW_DIST_MIN, D)
    x, y = centre[0] + n[0] * D, centre[1] + n[1] * D
    yaw = math.atan2(-n[1], -n[0])
    return x, y, yaw


# --------------------------------------------------------------------------- #
# Итоговые записи по изоляторам
# --------------------------------------------------------------------------- #
@dataclass
class TowerRecord:
    tower_id: int
    x: float
    y: float
    face: Optional[Tuple[float, float]] = None
    face_confirmed: bool = False
    centre_obs: int = 1
    votes: Dict[int, Dict[str, float]] = field(default_factory=dict)   # номер -> {цвет: вес}
    obs_count: Dict[int, int] = field(default_factory=dict)

    def update_centre(self, x: float, y: float, weight: float = 1.0) -> None:
        n = self.centre_obs
        self.x = (self.x * n + x * weight) / (n + weight)
        self.y = (self.y * n + y * weight) / (n + weight)
        self.centre_obs = n + weight

    def add_vote(self, number: int, color: str, weight: float) -> None:
        v = self.votes.setdefault(number, {})
        v[color] = v.get(color, 0.0) + weight
        self.obs_count[number] = self.obs_count.get(number, 0) + 1

    def reset_votes(self) -> None:
        self.votes.clear()
        self.obs_count.clear()

    def decided(self, number: int) -> Optional[Tuple[str, float]]:
        v = self.votes.get(number)
        if not v:
            return None
        col = max(v, key=v.get)
        total = sum(v.values())
        return col, v[col] / total if total > 0 else 0.0


def records_to_rows(towers: Sequence[TowerRecord]) -> List[dict]:
    """Строки для публикации в /insulators (только изоляторы с определённым цветом)."""
    rows = []
    for t in towers:
        if t.face is None or not t.face_confirmed:
            continue
        for n in TS.INSULATOR_NUMBERS:
            d = t.decided(n)
            if d is None:
                continue
            color, conf = d
            state = TS.STATE_BY_COLOR[color]
            rows.append({
                "tower_id": t.tower_id, "x": t.x, "y": t.y, "number": n,
                "color": color, "state": state, "state_ru": TS.STATE_RU[state],
                "observations": t.obs_count.get(n, 0), "confidence": conf,
            })
    return rows
