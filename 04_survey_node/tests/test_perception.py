#!/usr/bin/env python3
"""Офлайн-проверка зрения/геометрии на синтетических изображениях (без ROS и Gazebo).

Рисуем упрощённые виды сверху и спереди по тем же размерам, что и в SDF-моделях, и проверяем:
  * верхние изоляторы → пары → центры опор (ошибка << 0.2 м);
  * синяя табличка определяет лицевую сторону;
  * цвета и номера изоляторов считываются верно (в том числе с «мешающими» чёрными клетками маркеров).

Запуск:  python3 04_survey_node/tests/test_perception.py [--seeds 30] [--save out_dir]
"""

from __future__ import annotations

import argparse
import math
import random
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "04_survey_node"))
sys.path.insert(0, str(ROOT / "03_world_generation"))

from lep_common import tower_spec as TS  # noqa: E402
from lep_common.config import load_arena  # noqa: E402
import generate_world as gw  # noqa: E402
import lep_logic as LG  # noqa: E402
import lep_perception as LP  # noqa: E402

W, H, FX = 640, 480, 254.0
K = np.array([[FX, 0, W / 2], [0, FX, H / 2], [0, 0, 1.0]])
BGR = {"black": (12, 12, 12), "brown": (15, 69, 140), "red": (12, 12, 225)}
BLUE_BGR = (255, 31, 0)


def cam_down(x, y, z):
    R = np.array([[1, 0, 0], [0, -1, 0], [0, 0, -1.0]]).T  # столбцы: x_cam, y_cam, z_cam в map
    # x_cam=(1,0,0), y_cam=(0,-1,0), z_cam=(0,0,-1)
    R = np.column_stack([(1, 0, 0), (0, -1, 0), (0, 0, -1)])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = (x, y, z)
    return LP.CameraView(K, T, W, H)


def cam_front(x, y, z, yaw):
    f = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    zc = f
    yc = np.array([0, 0, -1.0])
    xc = np.cross(yc, zc)
    T = np.eye(4)
    T[:3, :3] = np.column_stack([xc, yc, zc])
    T[:3, 3] = (x, y, z)
    return LP.CameraView(K, T, W, H)


def poly(img, cam, pts, color):
    uv = []
    for p in pts:
        r = cam.project(p)
        if r is None:
            return
        uv.append((r[0], r[1]))
    cv2.fillConvexPoly(img, np.round(np.array(uv)).astype(np.int32), color)


_TEX = {}


def _texture(mid):
    if mid not in _TEX:
        _TEX[mid] = cv2.imread(str(ROOT / "generated" / "models" / "aruco_markers" / f"m_{mid}.png"))
    return _TEX[mid]


def draw_markers(img, cam, arena):
    """Реальные текстуры ArUco, наложенные на землю гомографией (как в Gazebo)."""
    S = arena.white_size
    for m in arena.markers():
        corners = [(m["x"] - S / 2, m["y"] + S / 2, 0), (m["x"] + S / 2, m["y"] + S / 2, 0),
                   (m["x"] + S / 2, m["y"] - S / 2, 0), (m["x"] - S / 2, m["y"] - S / 2, 0)]
        pr = [cam.project(c) for c in corners]
        if any(p is None for p in pr):
            continue
        dst = np.array([[p[0], p[1]] for p in pr], np.float32)
        if dst[:, 0].max() < 0 or dst[:, 0].min() > W or dst[:, 1].max() < 0 or dst[:, 1].min() > H:
            continue
        tex = _texture(m["id"])
        th, tw = tex.shape[:2]
        src = np.array([[0, 0], [tw, 0], [tw, th], [0, th]], np.float32)
        Hm = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(tex, Hm, (W, H), flags=cv2.INTER_AREA)
        mask = cv2.warpPerspective(np.full((th, tw), 255, np.uint8), Hm, (W, H))
        img[mask > 127] = warped[mask > 127]


def draw_world(img, cam, desc, arena, top=False):
    img[:] = (180, 180, 180)
    draw_markers(img, cam, arena)
    # провода (тёмно-серые линии вдоль линии опор)
    for sp in desc["spans"]:
        for w in sp["wires"]:
            pa, pb = cam.project(w["start"]), cam.project(w["end"])
            if pa and pb:
                cv2.line(img, (int(pa[0]), int(pa[1])), (int(pb[0]), int(pb[1])), (85, 85, 85), 1)
    for t in desc["towers"]:
        yaw = t["face_yaw"]
        cx, cy = t["x"], t["y"]
        # корпус (серый квадрат основания) — для вида сверху
        hw = 0.3
        for (a1, b1), (a2, b2) in zip(((hw, hw), (-hw, hw), (-hw, -hw), (hw, -hw)), ((-hw, hw), (-hw, -hw), (hw, -hw), (hw, hw))):
            p1 = cam.project(TS.tower_to_world(cx, cy, yaw, (a1, b1, 0.03)))
            p2 = cam.project(TS.tower_to_world(cx, cy, yaw, (a2, b2, 0.03)))
            if p1 and p2:
                cv2.line(img, (int(p1[0]), int(p1[1])), (int(p2[0]), int(p2[1])), (120, 120, 120), 3)
        # табличка
        px = TS.plate_front_distance()
        pz = TS.PLATE_CENTER_Z
        h = TS.PLATE_SIZE / 2
        o = cam.origin
        front_visible = (o[0] - cx) * math.cos(yaw) + (o[1] - cy) * math.sin(yaw) > px
        poly(img, cam, [TS.tower_to_world(cx, cy, yaw, (px, sy * h, pz + sz * h)) for sy, sz in ((1, 1), (-1, 1), (-1, -1), (1, -1))],
             BLUE_BGR if front_visible else (140, 140, 140))
        # траверсы
        for tier, zt in TS.ARM_TIER_Z.items():
            a = TS.tower_to_world(cx, cy, yaw, (0, -TS.ARM_TIP, zt))
            b = TS.tower_to_world(cx, cy, yaw, (0, TS.ARM_TIP, zt))
            pa, pb = cam.project(a), cam.project(b)
            if pa and pb:
                cv2.line(img, (int(pa[0]), int(pa[1])), (int(pb[0]), int(pb[1])), (125, 125, 125), 2)
        # изоляторы
        for ins in t["insulators"]:
            col = BGR[ins["color"]]
            c = ins["center"]
            if top:
                # диск сверху (z верхней грани)
                p = TS.insulator_top_local(ins["number"])
                pt = TS.tower_to_world(cx, cy, yaw, (p[0], p[1], TS.DOT_PLANE_Z))
                r = cam.project(pt)
                if r and ins["number"] in (1, 2):
                    rad = TS.INSULATOR_DIAMETER / 2 * cam.fx / r[2]
                    cv2.circle(img, (int(round(r[0])), int(round(r[1]))), max(1, int(round(rad))), col, -1)
            else:
                o = cam.origin
                dvec = np.array([c[0] - o[0], c[1] - o[1], 0.0])
                dvec /= np.linalg.norm(dvec)
                side = np.array([-dvec[1], dvec[0], 0.0])
                hwid, hh = TS.INSULATOR_DIAMETER / 2, TS.INSULATOR_LENGTH / 2
                corners = []
                for sx, sz in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
                    corners.append(np.array(c) + side * sx * hwid * 0.8 + np.array([0, 0, sz * hh]))
                poly(img, cam, corners, col)
    return img


STATS = {}


def run_seed(seed, arena, save=None, verbose=False):
    rng = random.Random(seed)
    layout = None
    while layout is None:
        layout = gw.try_layout(rng, arena, 2.0, "random", 0.08, gw.START_CLEARANCE)
    colors = gw.assign_colors(rng)
    desc = gw.build_description(layout, colors, arena, seed)
    errs = []

    # ---- вид сверху: те же проходы, что и в миссии (основной + повторный сдвинутый)
    img = np.zeros((H, W, 3), np.uint8)
    dm = LG.DotMap()
    mxy = [(m['x'], m['y']) for m in arena.markers()]
    x0, x1 = arena.x_min + 0.5, arena.x_max - 0.5
    y0, y1 = arena.y_min + 0.5, arena.y_max - 0.5
    passes = [(3.4, 2.6, False), (2.4, 2.0, True)]
    hyps = []
    used_pass = 0
    for pi, (z_scan, spacing, shifted) in enumerate(passes, start=1):
        for (x, y) in LG.grid_waypoints(x0, x1, y0, y1, spacing, shifted):
            cam = cam_down(x, y, z_scan)
            draw_world(img, cam, desc, arena, top=True)
            dm.add_dots(LP.detect_top_dots(img, cam, markers_xy=mxy))
            if save and seed == 0 and pi == 1 and abs(x - 5.2) < 0.3 and abs(y) < 1.2:
                cv2.imwrite(str(Path(save) / "top.png"), img)
        hyps = LG.find_towers(dm.clusters)
        used_pass = pi
        if len(hyps) >= 3:
            break
    STATS[used_pass] = STATS.get(used_pass, 0) + 1
    truth = [(t["x"], t["y"]) for t in desc["towers"]]
    if len(hyps) != 3:
        errs.append(f"найдено {len(hyps)} опор вместо 3 (после {used_pass} прохода)")
    for hp in hyps:
        d = min(math.hypot(hp.x - tx, hp.y - ty) for tx, ty in truth)
        if d > 0.08:
            errs.append(f"центр опоры ошибся на {d:.3f} м")

    # ---- вид спереди
    for t in desc["towers"]:
        f_true = np.array(t["face_direction"])
        for side in (+1, -1):
            n = tuple(f_true * side)          # сторона обзора
            vx, vy, yaw = LG.viewpoint((t["x"], t["y"]), tuple(f_true), side,
                                       [(o["x"], o["y"]) for o in desc["towers"] if o is not t])
            # ошибка позиционирования дрона ~ 0.1 м
            vx += rng.uniform(-0.1, 0.1)
            vy += rng.uniform(-0.1, 0.1)
            cam = cam_front(vx, vy, 1.0, yaw + rng.uniform(-0.03, 0.03))
            img = np.zeros((H, W, 3), np.uint8)
            draw_world(img, cam, desc, arena)
            if save and seed == 0 and t["id"] == 1:
                cv2.imwrite(str(Path(save) / f"front_t1_side{side}.png"), img)
            # оценка центра с ошибкой 0.08 м
            est = (t["x"] + rng.uniform(-0.08, 0.08), t["y"] + rng.uniform(-0.08, 0.08))
            pl = LP.find_plate(img, cam, est, n)
            if side == +1 and not pl.visible:
                errs.append(f"опора {t['id']}: табличка не найдена с лицевой стороны")
                continue
            if side == -1 and pl.visible:
                errs.append(f"опора {t['id']}: табличка 'видна' с тыла")
                continue
            if side == +1:
                ce = math.hypot(pl.centre_xy[0] - t["x"], pl.centre_xy[1] - t["y"])
                if ce > 0.12:
                    errs.append(f"опора {t['id']}: центр по табличке ошибся на {ce:.3f}")
                obs = LP.classify_slots(img, cam, pl.centre_xy, n)
                for ins in t["insulators"]:
                    o = obs[ins["number"]]
                    if o.color != ins["color"]:
                        errs.append(f"опора {t['id']} изолятор {ins['number']}: {o.color} вместо {ins['color']}")
    if verbose and errs:
        print(f"seed {seed}: ", *errs, sep="\n   ")
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=20)
    ap.add_argument("--save", default=None)
    args = ap.parse_args()
    if args.save:
        Path(args.save).mkdir(parents=True, exist_ok=True)
    arena = load_arena()

    # проверка соглашения осей
    T = np.eye(4)
    T[:3, :3] = np.column_stack([(1, 0, 0), (0, -1, 0), (0, 0, -1)])
    assert LP.ensure_optical(T, np.array([0, 0, -1]))[1] == "optical"
    Tb = np.eye(4)
    Tb[:3, :3] = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0.0]])  # x_body вниз
    assert LP.ensure_optical(Tb, np.array([0, 0, -1]))[1] == "body->optical"

    bad = 0
    for s in range(args.seeds):
        e = run_seed(s, arena, args.save, verbose=True)
        bad += bool(e)
    print(f"Итого: {args.seeds - bad}/{args.seeds} миров без ошибок; найдено за N проходов: {STATS}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

