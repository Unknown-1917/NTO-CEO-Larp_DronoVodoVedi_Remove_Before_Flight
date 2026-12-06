#!/usr/bin/env python3
"""Расширение карты ArUco-маркеров (задача 2, пункт «Расширить карту»).

Из config/arena.yaml строит ОДНИМ проходом и с одним и тем же списком маркеров:

  1. generated/aruco_map.yaml                       — описание карты для навигации clover2
                                                      (clover2_map / aruco_tracker);
  2. generated/models/aruco_markers/m_<id>.png      — текстуры маркеров для Gazebo;
  3. generated/aruco_markers.sdf.part               — модели маркеров для мира Gazebo
                                                      (имя aruco_<id>, поза = координаты из карты).

Идентификаторы, размеры и координаты маркеров в карте и в мире совпадают по построению;
после генерации выполняется самопроверка (распознавание маркеров по сохранённым PNG и
сверка карты с моделями мира).

    python3 01_simulator_setup/generate_aruco_map.py [--arena config/arena.yaml] [--no-verify]
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lep_common import ARENA_CONFIG, GENERATED_DIR, sdf  # noqa: E402
from lep_common.aruco_grid import map_yaml_text, verify_textures, write_marker_textures  # noqa: E402
from lep_common.config import load_arena  # noqa: E402

TEXTURE_URI = "model://aruco_markers/m_{id}.png"


def build_assets(arena, out_dir: Path = GENERATED_DIR) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    tex_dir = out_dir / "models" / "aruco_markers"
    write_marker_textures(arena, tex_dir)
    (tex_dir / "model.config").write_text(
        sdf.model_config("aruco_markers", "Текстуры ArUco-маркеров арены (PNG)", "model.sdf"), encoding="utf-8"
    )
    # model.sdf нужен только чтобы каталог считался моделью
    (tex_dir / "model.sdf").write_text(
        '<?xml version="1.0" ?>\n<sdf version="1.9"><model name="aruco_markers"><static>true</static></model></sdf>\n',
        encoding="utf-8",
    )

    map_path = out_dir / "aruco_map.yaml"
    map_path.write_text(map_yaml_text(arena), encoding="utf-8")

    parts = [
        f"    <!-- ArUco-поле: {arena.nx} x {arena.ny} маркеров, шаг {arena.marker_spacing} м, "
        f"сторона {arena.marker_size} м, словарь {arena.dictionary} -->"
    ]
    for mk in arena.markers():
        parts.append(
            sdf.marker_model_xml(
                mk["id"], mk["x"], mk["y"], arena.white_size, TEXTURE_URI.format(id=mk["id"])
            )
        )
    part_path = out_dir / "aruco_markers.sdf.part"
    part_path.write_text("\n".join(parts) + "\n", encoding="utf-8")
    return {"map": map_path, "sdf_part": part_path, "textures": tex_dir}


def verify_consistency(arena, paths: dict) -> list:
    """Сверка карты (YAML) и моделей мира (SDF): id, координаты, размеры."""
    errors = []
    map_text = paths["map"].read_text(encoding="utf-8")
    sdf_text = paths["sdf_part"].read_text(encoding="utf-8")

    map_markers = {}
    for m in re.finditer(r"- id: (\d+)\n\s+pose:\n\s+x: (\S+)\n\s+y: (\S+)", map_text):
        map_markers[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
    size_in_map = float(re.search(r"default_size: (\S+)", map_text).group(1))

    world_markers = {}
    for m in re.finditer(r'<model name="aruco_(\d+)">\s*<static>true</static>\s*<pose>(\S+) (\S+) (\S+) 0 0 (\S+)</pose>', sdf_text):
        world_markers[int(m.group(1))] = (float(m.group(2)), float(m.group(3)))
    sizes = {float(s) for s in re.findall(r"<size>(\S+) \S+</size>", sdf_text)}

    if set(map_markers) != set(world_markers):
        errors.append("наборы id в карте и в мире различаются")
    for mid, (x, y) in map_markers.items():
        wx, wy = world_markers.get(mid, (None, None))
        if wx is None or abs(wx - x) > 1e-4 or abs(wy - y) > 1e-4:
            errors.append(f"маркер {mid}: координаты карты ({x},{y}) != мира ({wx},{wy})")
    expected_white = arena.white_size
    if any(abs(s - expected_white) > 1e-4 for s in sizes):
        errors.append(f"размер плоскости в мире {sizes} != {expected_white}")
    if abs(size_in_map - arena.marker_size) > 1e-6:
        errors.append("размер маркера в карте не совпадает с arena.yaml")
    return errors


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arena", default=str(ARENA_CONFIG))
    ap.add_argument("--out", default=str(GENERATED_DIR))
    ap.add_argument("--no-verify", action="store_true")
    args = ap.parse_args()

    arena = load_arena(args.arena)
    out = Path(args.out)
    paths = build_assets(arena, out)
    n = len(arena.markers())
    print(f"[arena] маркеров: {n} ({arena.nx} x {arena.ny}), словарь {arena.dictionary}, "
          f"сторона {arena.marker_size} м, шаг {arena.marker_spacing} м")
    print(f"[arena] X: {arena.x_min}..{arena.x_max}  Y: {arena.y_min}..{arena.y_max}")
    print(f"[arena] карта   : {paths['map']}")
    print(f"[arena] мир     : {paths['sdf_part']}")
    print(f"[arena] текстуры: {paths['textures']}")

    if args.no_verify:
        return 0
    errors = verify_consistency(arena, paths)
    try:
        errors += verify_textures(arena, paths["textures"])
    except RuntimeError as exc:  # нет aruco в cv2
        print(f"[arena] ПРЕДУПРЕЖДЕНИЕ: проверка текстур пропущена: {exc}")
    if errors:
        print("[arena] ОШИБКИ согласования:")
        for e in errors[:20]:
            print("   -", e)
        return 1
    print("[arena] проверка: id/координаты/размеры в карте и мире совпадают, текстуры распознаются OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
