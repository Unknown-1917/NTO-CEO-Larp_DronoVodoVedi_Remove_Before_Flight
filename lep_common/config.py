"""Загрузка конфигурации арены и вспомогательные функции."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import yaml

from . import ARENA_CONFIG


@dataclass
class Zone:
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (
            self.x_min + margin <= x <= self.x_max - margin
            and self.y_min + margin <= y <= self.y_max - margin
        )


@dataclass
class Arena:
    dictionary: str = "4X4_1000"
    marker_size: float = 0.36
    marker_spacing: float = 1.0
    first_marker_id: int = 0
    x_min: float = -1.0
    x_max: float = 13.0
    y_min: float = -6.0
    y_max: float = 6.0
    margin_cells: int = 1
    cell_px: int = 12
    texture_rot90: int = 0
    texture_flip_h: bool = False
    texture_flip_v: bool = False
    start: tuple = (0.0, 0.0)
    lep_zone: Zone = field(default_factory=lambda: Zone(1.5, 11.5, -4.0, 4.0))

    # ---- сетка маркеров -------------------------------------------------- #
    @property
    def nx(self) -> int:
        return int(round((self.x_max - self.x_min) / self.marker_spacing)) + 1

    @property
    def ny(self) -> int:
        return int(round((self.y_max - self.y_min) / self.marker_spacing)) + 1

    def markers(self):
        """Список маркеров [{'id','x','y'}] — порядок: по строкам (Y), затем по X."""
        out = []
        mid = self.first_marker_id
        for iy in range(self.ny):
            for ix in range(self.nx):
                out.append(
                    {
                        "id": mid,
                        "x": round(self.x_min + ix * self.marker_spacing, 6),
                        "y": round(self.y_min + iy * self.marker_spacing, 6),
                    }
                )
                mid += 1
        return out

    @property
    def white_size(self) -> float:
        """Сторона белой подложки маркера (с полем), м."""
        cells = 6 + 2 * self.margin_cells
        return self.marker_size * cells / 6.0

    def nearest_marker_cheb(self, x: float, y: float) -> float:
        """Чебышёвское расстояние до центра ближайшего маркера сетки."""
        gx = self.x_min + round((x - self.x_min) / self.marker_spacing) * self.marker_spacing
        gy = self.y_min + round((y - self.y_min) / self.marker_spacing) * self.marker_spacing
        gx = min(max(gx, self.x_min), self.x_max)
        gy = min(max(gy, self.y_min), self.y_max)
        return max(abs(x - gx), abs(y - gy))

    def inside_map(self, x: float, y: float, margin: float = 0.0) -> bool:
        half = self.marker_size / 2.0
        return (
            self.x_min - half + margin <= x <= self.x_max + half - margin
            and self.y_min - half + margin <= y <= self.y_max + half - margin
        )


def load_arena(path: Path | str | None = None) -> Arena:
    path = Path(path) if path else ARENA_CONFIG
    with open(path, "r", encoding="utf-8") as fh:
        raw = yaml.safe_load(fh) or {}

    zone_raw = raw.pop("lep_zone", None)
    start_raw = raw.pop("start", None)
    arena = Arena(**{k: v for k, v in raw.items() if k in Arena.__dataclass_fields__})
    if zone_raw:
        arena.lep_zone = Zone(
            float(zone_raw["x_min"]),
            float(zone_raw["x_max"]),
            float(zone_raw["y_min"]),
            float(zone_raw["y_max"]),
        )
    if start_raw:
        arena.start = (float(start_raw["x"]), float(start_raw["y"]))
    return arena


def angle_wrap(a: float) -> float:
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a
