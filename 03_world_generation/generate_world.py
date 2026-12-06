#!/usr/bin/env python3
"""Случайная генерация мира Gazebo с макетом ЛЭП (задача 4).

Что делает скрипт
-----------------
* Размещает 3 опоры на одной линии: направление линии, положения второй опоры и
  ориентация лицевых сторон выбираются случайно.
* Расстояние от первой до последней опоры — 5…10 м; между соседними — не менее
  `--min-gap` м (по умолчанию 2.0 > требуемого минимума 1 м: дрон должен безопасно
  подлететь к лицевой стороне, оставаясь между опорами).
* Все опоры, изоляторы и провода находятся в пределах карты ArUco-маркеров; точки
  подвеса верхних изоляторов не лежат на самих маркерах (чтобы не перекрывать их).
* На каждой опоре 4 изолятора (позиции 1–4 из модели), между соседними опорами —
  по одному проводу для каждой позиции: итого 12 изоляторов и 2 пролёта × 4 провода = 8.
* Цвет каждого изолятора выбирается случайно из чёрного/коричневого/красного;
  в каждом мире присутствуют изоляторы всех трёх цветов.
* Сохраняет эталонное описание мира (generated/world_description.json):
  идентификаторы опор, координаты центров оснований и направления лицевых сторон
  в системе aruco_map (= `map`), номера изоляторов, их цвета и состояния.
  ROS-нода обследования эти данные НЕ использует (их читает только веб-интерфейс —
  для схемы проводов — и проверяющий).

Запуск
------
    python3 03_world_generation/generate_world.py [--seed 42] [--out generated]
"""

from __future__ import annotations

import argparse
import json
import math
import os
import random
import sys
from datetime import datetime, timezone
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from lep_common import ARENA_CONFIG, GENERATED_DIR, sdf  # noqa: E402
from lep_common import tower_spec as TS  # noqa: E402
from lep_common.config import load_arena  # noqa: E402

LINE_LENGTH_RANGE = (5.0, 10.0)      # первая–последняя опора, м (по условию)
MIN_ADJACENT_SPEC = 1.0              # требование условия, м
START_CLEARANCE = 2.5                # минимальное расстояние от точки взлёта до опоры, м


# --------------------------------------------------------------------------- #
# Размещение
# --------------------------------------------------------------------------- #
def footprint_points(cx, cy, yaw):
    """Характерные точки габарита опоры (мировые XY): основание + концы траверс."""
    local = [(0.35, 0.35), (0.35, -0.35), (-0.35, 0.35), (-0.35, -0.35),
             (0.0, TS.ARM_TIP + 0.07), (0.0, -TS.ARM_TIP - 0.07)]
    pts = []
    for lx, ly in local:
        x, y, _ = TS.tower_to_world(cx, cy, yaw, (lx, ly, 0.0))
        pts.append((x, y))
    return pts


def try_layout(rng, arena, min_gap, face_mode, marker_clearance, start_clearance):
    zone = arena.lep_zone
    total = rng.uniform(*LINE_LENGTH_RANGE)
    if total < 2 * min_gap:
        return None
    t_mid = rng.uniform(min_gap, total - min_gap)
    theta = rng.uniform(-math.pi, math.pi)
    ux, uy = math.cos(theta), math.sin(theta)
    p1 = (rng.uniform(zone.x_min, zone.x_max), rng.uniform(zone.y_min, zone.y_max))
    centers = [(p1[0] + ux * t, p1[1] + uy * t) for t in (0.0, t_mid, total)]

    if not all(zone.contains(x, y) for x, y in centers):
        return None

    # порядок: опора №1 — ближайшая к точке взлёта
    sx, sy = arena.start
    if math.hypot(centers[-1][0] - sx, centers[-1][1] - sy) < math.hypot(centers[0][0] - sx, centers[0][1] - sy):
        centers.reverse()
        ux, uy = -ux, -uy
    if any(math.hypot(x - sx, y - sy) < start_clearance for x, y in centers):
        return None

    # лицевые стороны: нормаль ±u (траверсы поперёк линии, провода вдоль неё)
    if face_mode == "aligned":
        s = rng.choice((-1, 1))
        signs = [s, s, s]
    else:
        signs = [rng.choice((-1, 1)) for _ in range(3)]
    yaws = [math.atan2(uy * s, ux * s) for s in signs]

    for (cx, cy), yaw in zip(centers, yaws):
        for px, py in footprint_points(cx, cy, yaw):
            if not arena.inside_map(px, py, margin=0.5):
                return None
        if marker_clearance:
            for num in (1, 2):
                top = TS.insulator_top_local(num)
                wx, wy, _ = TS.tower_to_world(cx, cy, yaw, top)
                if arena.nearest_marker_cheb(wx, wy) < arena.marker_size / 2.0 + marker_clearance:
                    return None
    return {"centers": centers, "signs": signs, "yaws": yaws, "u": (ux, uy),
            "total": total, "theta": theta}


def assign_colors(rng):
    """12 цветов; гарантированно присутствуют все три."""
    slots = [(t, n) for t in range(3) for n in TS.INSULATOR_NUMBERS]
    colors = {slot: rng.choice(TS.COLOR_NAMES) for slot in slots}
    forced = rng.sample(slots, 3)
    for slot, color in zip(forced, rng.sample(TS.COLOR_NAMES, 3)):
        colors[slot] = color
    return colors


# --------------------------------------------------------------------------- #
# Сборка описания и SDF
# --------------------------------------------------------------------------- #
def build_description(layout, colors, arena, seed):
    towers = []
    for k, ((cx, cy), yaw, sign) in enumerate(zip(layout["centers"], layout["yaws"], layout["signs"]), start=1):
        ins = []
        for n in TS.INSULATOR_NUMBERS:
            color = colors[(k - 1, n)]
            c = TS.tower_to_world(cx, cy, yaw, TS.insulator_center_local(n))
            top = TS.tower_to_world(cx, cy, yaw, TS.insulator_top_local(n))
            bot = TS.tower_to_world(cx, cy, yaw, TS.insulator_bottom_local(n))
            ins.append({
                "number": n,
                "color": color,
                "state": TS.STATE_BY_COLOR[color],
                "state_ru": TS.STATE_RU[TS.STATE_BY_COLOR[color]],
                "center": [round(v, 4) for v in c],
                "top": [round(v, 4) for v in top],
                "bottom": [round(v, 4) for v in bot],
            })
        towers.append({
            "id": k,
            "x": round(cx, 4),
            "y": round(cy, 4),
            "face_yaw": round(yaw, 5),
            "face_yaw_deg": round(math.degrees(yaw), 2),
            "face_direction": [round(math.cos(yaw), 5), round(math.sin(yaw), 5)],
            "face_sign_along_line": sign,
            "insulators": ins,
        })

    spans = []
    for a, b in zip(towers[:-1], towers[1:]):
        wires = []
        for n in TS.INSULATOR_NUMBERS:
            pa = next(i for i in a["insulators"] if i["number"] == n)["bottom"]
            pb = next(i for i in b["insulators"] if i["number"] == n)["bottom"]
            wires.append({"number": n, "start": pa, "end": pb})
        spans.append({"from": a["id"], "to": b["id"], "wires": wires})

    ux, uy = layout["u"]
    d13 = math.dist(layout["centers"][0], layout["centers"][2])
    return {
        "_note": ("ЭТАЛОН мира для проверки и визуализации. ROS-нода обследования эти данные "
                  "не читает: координаты опор и состояние изоляторов она определяет по камерам."),
        "generated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "seed": seed,
        "frame": "aruco_map (= map в clover2)",
        "world_name": sdf.WORLD_NAME,
        "start": {"x": arena.start[0], "y": arena.start[1]},
        "aruco_map": {
            "file": "aruco_map.yaml",
            "x": [arena.x_min, arena.x_max],
            "y": [arena.y_min, arena.y_max],
            "marker_size": arena.marker_size,
            "spacing": arena.marker_spacing,
        },
        "line": {
            "direction": [round(ux, 5), round(uy, 5)],
            "direction_deg": round(math.degrees(math.atan2(uy, ux)), 2),
            "length_first_last": round(d13, 3),
            "gaps": [round(math.dist(layout["centers"][i], layout["centers"][i + 1]), 3) for i in range(2)],
        },
        "colors_to_states": {c: TS.STATE_BY_COLOR[c] for c in TS.COLOR_NAMES},
        "towers": towers,
        "spans": spans,
    }


def build_world_sdf(desc, markers_part: str) -> str:
    body = [markers_part.rstrip("\n"), ""]
    body.append("    <!-- ===== Опоры ЛЭП: +X модели = лицевая сторона (синяя табличка) ===== -->")
    for t in desc["towers"]:
        body.append(sdf.include_xml("model://lep_tower", f"tower_{t['id']}",
                                    sdf.pose_str(t["x"], t["y"], 0.0, 0, 0, t["face_yaw"])))
    body.append("    <!-- ===== Изоляторы: tower_<id> / номер 1–4, цвет = состояние ===== -->")
    for t in desc["towers"]:
        for ins in t["insulators"]:
            x, y, z = ins["top"]
            body.append(sdf.include_xml(f"model://lep_insulator_{ins['color']}",
                                        f"insulator_t{t['id']}_n{ins['number']}",
                                        sdf.pose_str(x, y, z, 0, 0, t["face_yaw"])))
    body.append("    <!-- ===== Пролёты: провода между одноимёнными позициями изоляторов ===== -->")
    for sp in desc["spans"]:
        wires = {w["number"]: (tuple(w["start"]), tuple(w["end"])) for w in sp["wires"]}
        body.append(sdf.span_model_xml(f"span_{sp['from']}_{sp['to']}", wires, as_sdf=False))
    comment = (
        f"seed={desc['seed']}  line_dir={desc['line']['direction_deg']} deg  "
        f"first-last={desc['line']['length_first_last']} m"
    )
    return sdf.world_xml("\n".join(body), comment=comment)


# --------------------------------------------------------------------------- #
# Самопроверка требований генерации (п. 4.1–4.3)
# --------------------------------------------------------------------------- #
def validate(desc, arena, min_gap) -> list:
    errs = []
    t = desc["towers"]
    if len(t) != 3:
        errs.append("должно быть 3 опоры")
    d13 = math.dist((t[0]["x"], t[0]["y"]), (t[2]["x"], t[2]["y"]))
    if not (LINE_LENGTH_RANGE[0] - 1e-6 <= d13 <= LINE_LENGTH_RANGE[1] + 1e-6):
        errs.append(f"расстояние первая–последняя {d13:.2f} вне [5,10]")
    for a, b in zip(t[:-1], t[1:]):
        d = math.dist((a["x"], a["y"]), (b["x"], b["y"]))
        if d < max(MIN_ADJACENT_SPEC, min_gap) - 1e-6:
            errs.append(f"расстояние между опорами {a['id']}-{b['id']} = {d:.2f} м мало")
    all_ins = [i for tw in t for i in tw["insulators"]]
    if len(all_ins) != 12:
        errs.append("изоляторов должно быть 12")
    if {i["color"] for i in all_ins} != set(TS.COLOR_NAMES):
        errs.append("в мире должны присутствовать все три цвета")
    if sum(len(s["wires"]) for s in desc["spans"]) != 8 or len(desc["spans"]) != 2:
        errs.append("должно быть 2 пролёта по 4 провода")
    for tw in t:
        for px, py in footprint_points(tw["x"], tw["y"], tw["face_yaw"]):
            if not arena.inside_map(px, py):
                errs.append(f"опора {tw['id']} выходит за карту маркеров")
                break
    for sp in desc["spans"]:
        for w in sp["wires"]:
            for p in (w["start"], w["end"]):
                if not arena.inside_map(p[0], p[1]):
                    errs.append("провод выходит за карту маркеров")
    return errs


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seed", type=int, default=None, help="зерно ГСЧ (по умолчанию случайное; печатается и сохраняется)")
    ap.add_argument("--arena", default=str(ARENA_CONFIG))
    ap.add_argument("--out", default=str(GENERATED_DIR))
    ap.add_argument("--min-gap", type=float, default=2.0, help="мин. расстояние между соседними опорами, м (>=1)")
    ap.add_argument("--face-mode", choices=("random", "aligned"), default="random",
                    help="random: у каждой опоры случайная сторона; aligned: все лицевые стороны в одну сторону")
    ap.add_argument("--marker-clearance", type=float, default=0.08,
                    help="зазор от чёрной части маркера до точек подвеса верхних изоляторов, м (0 — не учитывать)")
    ap.add_argument("--max-tries", type=int, default=500000)
    args = ap.parse_args()

    if args.min_gap < MIN_ADJACENT_SPEC:
        ap.error("--min-gap не может быть меньше 1 м (требование условия)")

    arena = load_arena(args.arena)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    seed = args.seed if args.seed is not None else int.from_bytes(os.urandom(4), "little")
    rng = random.Random(seed)

    layout = None
    for attempt in range(1, args.max_tries + 1):
        layout = try_layout(rng, arena, args.min_gap, args.face_mode, args.marker_clearance, START_CLEARANCE)
        if layout:
            break
    if not layout:
        print("Не удалось разместить опоры в заданной зоне (проверьте config/arena.yaml)", file=sys.stderr)
        return 2

    colors = assign_colors(rng)
    desc = build_description(layout, colors, arena, seed)
    errors = validate(desc, arena, args.min_gap)
    if errors:
        print("ОШИБКИ валидации:", *errors, sep="\n  - ", file=sys.stderr)
        return 3

    # маркеры: если ещё не сгенерированы — генерируем здесь же
    part = out / "aruco_markers.sdf.part"
    map_file = out / "aruco_map.yaml"
    if not part.exists() or not map_file.exists():
        print("[world] маркеры/карта не найдены — генерирую (01_simulator_setup/generate_aruco_map.py)")
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "01_simulator_setup"))
        import generate_aruco_map  # noqa: E402

        generate_aruco_map.build_assets(arena, out)
    world_xml = build_world_sdf(desc, part.read_text(encoding="utf-8"))

    (out / "lep_world.sdf").write_text(world_xml, encoding="utf-8")
    (out / "world_description.json").write_text(json.dumps(desc, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"[world] seed = {seed}   (повторить мир: --seed {seed})")
    print(f"[world] попыток размещения: {attempt}")
    ln = desc["line"]
    print(f"[world] направление линии {ln['direction_deg']}°, длина первая–последняя {ln['length_first_last']} м, "
          f"пролёты {ln['gaps']}")
    for tw in desc["towers"]:
        row = " ".join(f"{i['number']}:{i['color']}" for i in tw["insulators"])
        print(f"[world]  опора {tw['id']}: ({tw['x']:.2f}, {tw['y']:.2f}) лицо {tw['face_yaw_deg']:7.1f}°   {row}")
    print(f"[world] мир        : {out / 'lep_world.sdf'}")
    print(f"[world] эталон     : {out / 'world_description.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
