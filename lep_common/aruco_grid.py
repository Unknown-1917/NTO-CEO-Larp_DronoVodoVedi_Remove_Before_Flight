"""Генерация ArUco-маркеров (PNG), карты (YAML) и проверка их согласованности."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from .config import Arena

try:  # cv2 нужен только для PNG-текстур и проверки
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


def _require_aruco():
    if cv2 is None or not hasattr(cv2, "aruco"):
        raise RuntimeError(
            "Нужен OpenCV с модулем aruco (python3-opencv в ROS 2 Jazzy / opencv-contrib-python)."
        )


def get_dictionary(name: str):
    _require_aruco()
    attr = f"DICT_{name.upper()}"
    if not hasattr(cv2.aruco, attr):
        raise ValueError(f"Неизвестный словарь ArUco: {name}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, attr))


def _draw_marker(dictionary, marker_id: int, side_px: int) -> np.ndarray:
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(dictionary, marker_id, side_px, borderBits=1)
    img = np.zeros((side_px, side_px), dtype=np.uint8)
    return cv2.aruco.drawMarker(dictionary, marker_id, side_px, img, 1)


def marker_texture(arena: Arena, marker_id: int) -> np.ndarray:
    """Квадратная картинка: маркер 6x6 клеток + белое поле margin_cells."""
    dictionary = get_dictionary(arena.dictionary)
    c = arena.cell_px
    inner = 6 * c
    marker = _draw_marker(dictionary, marker_id, inner)
    m = arena.margin_cells * c
    canvas = np.full((inner + 2 * m, inner + 2 * m), 255, dtype=np.uint8)
    canvas[m:m + inner, m:m + inner] = marker
    if arena.texture_rot90:
        canvas = np.rot90(canvas, arena.texture_rot90 % 4)
    if arena.texture_flip_h:
        canvas = np.fliplr(canvas)
    if arena.texture_flip_v:
        canvas = np.flipud(canvas)
    return np.ascontiguousarray(canvas)


def write_marker_textures(arena: Arena, out_dir: Path) -> list:
    _require_aruco()
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for mk in arena.markers():
        img = marker_texture(arena, mk["id"])
        p = out_dir / f"m_{mk['id']}.png"
        cv2.imwrite(str(p), cv2.cvtColor(img, cv2.COLOR_GRAY2BGR))
        paths.append(p)
    return paths


def map_yaml_text(arena: Arena, name: str = "lep_arena") -> str:
    """Карта в формате clover2_map (YAML)."""
    lines = [
        f"name: {name}",
        "frame_id: map",
        f"dict: {arena.dictionary}",
        f"default_size: {arena.marker_size}",
        "markers:",
    ]
    for mk in arena.markers():
        lines += [
            f"  - id: {mk['id']}",
            "    pose:",
            f"      x: {mk['x']}",
            f"      y: {mk['y']}",
            "    rot:",
            "      yaw: 0.0",
            f"    frame_id: map_aruco_{mk['id']}",
        ]
    return "\n".join(lines) + "\n"


def verify_textures(arena: Arena, tex_dir: Path) -> list:
    """Распознаёт маркеры в сохранённых PNG и сравнивает id и ориентацию.

    Возвращает список ошибок (пустой - всё согласовано).
    """
    _require_aruco()
    dictionary = get_dictionary(arena.dictionary)
    if hasattr(cv2.aruco, "ArucoDetector"):
        detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
        detect = lambda im: detector.detectMarkers(im)  # noqa: E731
    else:
        params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, "DetectorParameters_create") \
            else cv2.aruco.DetectorParameters()
        detect = lambda im: cv2.aruco.detectMarkers(im, dictionary, parameters=params)  # noqa: E731

    errors = []
    c = arena.cell_px
    m = arena.margin_cells * c
    for mk in arena.markers():
        p = tex_dir / f"m_{mk['id']}.png"
        if not p.exists():
            errors.append(f"нет текстуры {p.name}")
            continue
        img = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        # отменяем поправки текстуры (поворот/зеркала), чтобы проверить исходную ориентацию
        if arena.texture_flip_v:
            img = np.flipud(img)
        if arena.texture_flip_h:
            img = np.fliplr(img)
        if arena.texture_rot90:
            img = np.rot90(img, -(arena.texture_rot90 % 4))
        img = np.ascontiguousarray(img)
        corners, ids, _ = detect(img)
        if ids is None or mk["id"] not in ids.flatten().tolist():
            errors.append(f"маркер {mk['id']}: не распознан на текстуре {p.name}")
            continue
        idx = ids.flatten().tolist().index(mk["id"])
        tl = corners[idx].reshape(4, 2)[0]
        if abs(tl[0] - m) > 2 or abs(tl[1] - m) > 2:
            errors.append(f"маркер {mk['id']}: неверная ориентация (угол 0 в {tl.tolist()})")
    return errors
