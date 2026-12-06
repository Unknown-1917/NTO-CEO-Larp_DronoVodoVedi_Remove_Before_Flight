#!/usr/bin/env python3
"""Быстрый проволочный предпросмотр опоры (без Gazebo): PNG с видом спереди и сбоку.

    python3 02_lep_models/preview_model.py [out.png]
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lep_common import MODELS_DIR, tower_spec as TS  # noqa: E402


def rot(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = np.cos(roll), np.sin(roll), np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    return Rz @ Ry @ Rx


def load_boxes(sdf_path):
    root = ET.parse(sdf_path).getroot()
    out = []
    for vis in root.iter("visual"):
        pose = [float(v) for v in vis.find("pose").text.split()]
        box = vis.find("geometry/box/size")
        cyl = vis.find("geometry/cylinder")
        mat = vis.find("material/diffuse").text.split()
        color = tuple(int(float(c) * 255) for c in mat[:3])[::-1]
        if box is not None:
            size = [float(v) for v in box.text.split()]
            out.append(("box", pose, size, color))
        elif cyl is not None:
            r = float(cyl.find("radius").text)
            l = float(cyl.find("length").text)
            out.append(("box", pose, [2 * r, 2 * r, l], color))
    return out


def corners(pose, size):
    R = rot(*pose[3:])
    sx, sy, sz = [s / 2 for s in size]
    pts = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    return (R @ pts.T).T + np.array(pose[:3])


EDGES = [(0, 1), (0, 2), (0, 4), (1, 3), (1, 5), (2, 3), (2, 6), (3, 7), (4, 5), (4, 6), (5, 7), (6, 7)]


def render(items, view, scale=520, size=(700, 800)):
    img = np.full((size[1], size[0], 3), 245, np.uint8)
    for _, pose, sz, color in items:
        c = corners(pose, sz)
        if view == "front":       # смотрим вдоль -X: вправо = +Y
            pts2 = np.stack([c[:, 1], -c[:, 2]], 1)
        else:                      # сбоку (вдоль Y): вправо = -X ... показываем наклон граней
            pts2 = np.stack([c[:, 0], -c[:, 2]], 1)
        px = (pts2 * scale + np.array([size[0] / 2, size[1] - 60])).astype(int)
        for a, b in EDGES:
            cv2.line(img, tuple(px[a]), tuple(px[b]), color, 1, cv2.LINE_AA)
    return img


def main():
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("tower_preview.png")
    items = load_boxes(MODELS_DIR / "lep_tower" / "model.sdf")
    ins = []
    for n in TS.INSULATOR_NUMBERS:
        top = TS.insulator_top_local(n)
        color = "black" if n in (1, 4) else ("brown" if n == 2 else "red")
        for kind, pose, size, col in load_boxes(MODELS_DIR / f"lep_insulator_{color}" / "model.sdf"):
            p = list(pose)
            p[0] += top[0]
            p[1] += top[1]
            p[2] += top[2]
            ins.append((kind, p, size, col))
    allitems = items + ins
    img = np.hstack([render(allitems, "front"), render(allitems, "side")])
    cv2.putText(img, "front (view along -X, plate side): right=+Y", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
    cv2.putText(img, "side view (x to the right)", (710, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
    cv2.imwrite(str(out), img)
    print("saved", out)


if __name__ == "__main__":
    main()
