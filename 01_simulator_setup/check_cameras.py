#!/usr/bin/env python3
"""Проверка симулятора: обе камеры работают одновременно, топики и TF на месте.

    python3 01_simulator_setup/check_cameras.py [--save DIR]

Проверяет:
  * /main_camera/camera/{image_raw,camera_info}   — нижняя камера;
  * /front_camera/camera/{image_raw,camera_info}  — передняя камера;
  * TF map -> main_camera_link и map -> front_camera_link (оптические кадры: z вперёд);
  * направление взгляда: нижняя — вниз, передняя — по курсу дрона;
  * сколько ArUco-маркеров видит нижняя камера (локализация работает).
Сохраняет по кадру с каждой камеры в generated/camera_check/ (для глаз).
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from lep_common import GENERATED_DIR  # noqa: E402

import cv2  # noqa: E402
import rclpy  # noqa: E402
import tf2_ros  # noqa: E402
from cv_bridge import CvBridge  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, QoSReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from sensor_msgs.msg import CameraInfo, Image  # noqa: E402


def quat_to_R(q):
    x, y, z, w = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--save", default=str(GENERATED_DIR / "camera_check"))
    ap.add_argument("--timeout", type=float, default=15.0)
    args = ap.parse_args()

    rclpy.init()
    node = Node("lep_camera_check")
    qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
    data = {}
    for cam in ("main_camera", "front_camera"):
        node.create_subscription(Image, f"/{cam}/camera/image_raw", lambda m, c=cam: data.__setitem__((c, "img"), m), qos)
        node.create_subscription(CameraInfo, f"/{cam}/camera/camera_info", lambda m, c=cam: data.__setitem__((c, "info"), m), qos)
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)

    t0 = time.time()
    need = [(c, k) for c in ("main_camera", "front_camera") for k in ("img", "info")]
    while time.time() - t0 < args.timeout and not all(n in data for n in need):
        rclpy.spin_once(node, timeout_sec=0.2)
    time.sleep(1.0)
    for _ in range(10):
        rclpy.spin_once(node, timeout_sec=0.1)

    bad = 0
    br = CvBridge()
    Path(args.save).mkdir(parents=True, exist_ok=True)

    def line(ok, text):
        nonlocal bad
        print(("  \033[32m✔\033[0m " if ok else "  \033[31m✘\033[0m ") + text)
        bad += 0 if ok else 1

    for cam in ("main_camera", "front_camera"):
        print(f"\n[{cam}]")
        img, info = data.get((cam, "img")), data.get((cam, "info"))
        line(img is not None, f"/{cam}/camera/image_raw" + (f"  {img.width}x{img.height} {img.encoding}, frame_id={img.header.frame_id}" if img else " — НЕТ КАДРОВ"))
        line(info is not None, f"/{cam}/camera/camera_info" + (f"  fx={info.k[0]:.1f}, fy={info.k[4]:.1f}" if info else " — НЕТ"))
        if img is not None:
            bgr = br.imgmsg_to_cv2(img, "bgr8")
            cv2.imwrite(str(Path(args.save) / f"{cam}.png"), bgr)
            if cam == "main_camera":
                import importlib.util
                spec = importlib.util.spec_from_file_location("lp", Path(__file__).resolve().parents[1] / "04_survey_node" / "lep_perception.py")
                lp = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(lp)
                n = len(lp.detect_marker_quads(bgr))
                line(n > 0, f"ArUco-маркеров в кадре нижней камеры: {n}")
        frame = (img.header.frame_id if img else f"{cam}_link") or f"{cam}_link"
        try:
            tr = buf.lookup_transform("map", frame, Time())
            R = quat_to_R((tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w))
            z = R[:, 2]
            t = tr.transform.translation
            print(f"     поза в map: ({t.x:.2f}, {t.y:.2f}, {t.z:.2f}); ось взгляда (z кадра) = ({z[0]:.2f}, {z[1]:.2f}, {z[2]:.2f})")
            if cam == "main_camera":
                line(z[2] < -0.8, "нижняя камера смотрит вниз")
            else:
                line(abs(z[2]) < 0.35, "передняя камера смотрит горизонтально")
        except Exception as e:  # noqa: BLE001
            line(False, f"TF map -> {frame}: {e}")

    print(f"\nСнимки: {args.save}")
    print("ИТОГ:", "всё хорошо" if bad == 0 else f"проблем: {bad}")
    rclpy.shutdown()
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
