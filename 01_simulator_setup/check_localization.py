#!/usr/bin/env python3
"""Сверка локализации дрона с истинной позой в Gazebo.

Сравнивает TF map->base_link (локализация по ArUco-карте) с настоящей позой модели px4 в Gazebo.
Если текстуры маркеров в мире повёрнуты/отзеркалены относительно карты, расхождение будет большим
(по yaw - на 90/180 градусов, по XY - на метры).

Запуск: после старта симулятора и взлёта (или хотя бы когда дрон видит маркеры):
    python3 01_simulator_setup/check_localization.py
"""

import math
import re
import subprocess
import sys
import time

import rclpy
import tf2_ros
from rclpy.node import Node
from rclpy.time import Time

WORLD = "clover2_aruco"
MODEL = "px4"
TOPICS = (f"/world/{WORLD}/pose/info", f"/world/{WORLD}/dynamic_pose/info")


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def parse_model_pose(text: str, model: str):
    """Достаёт позу модели из текстового вывода gz.msgs.Pose_V."""
    for block in re.split(r"\bpose\s*\{", text):
        m = re.search(r'name:\s*"%s"' % re.escape(model), block)
        if not m:
            continue

        def num(section, key):
            sec = re.search(section + r"\s*\{([^}]*)\}", block)
            if not sec:
                return 0.0
            v = re.search(r"\b%s:\s*([-+0-9.eE]+)" % key, sec.group(1))
            return float(v.group(1)) if v else 0.0

        pos = (num("position", "x"), num("position", "y"), num("position", "z"))
        q = (num("orientation", "x"), num("orientation", "y"), num("orientation", "z"))
        w = 1.0
        sec = re.search(r"orientation\s*\{([^}]*)\}", block)
        if sec:
            v = re.search(r"\bw:\s*([-+0-9.eE]+)", sec.group(1))
            if v:
                w = float(v.group(1))
        return pos, yaw_from_quat(q[0], q[1], q[2], w)
    return None


def gz_pose():
    for topic in TOPICS:
        try:
            out = subprocess.run(["gz", "topic", "-e", "-t", topic, "-n", "1"],
                                 capture_output=True, text=True, timeout=15)
        except (FileNotFoundError, subprocess.TimeoutExpired):
            continue
        res = parse_model_pose(out.stdout, MODEL)
        if res:
            return res
    return None


def angle_diff(a, b):
    return (a - b + math.pi) % (2 * math.pi) - math.pi


def main() -> int:
    rclpy.init()
    node = Node("lep_localization_check")
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    tr = None
    t0 = time.time()
    while time.time() - t0 < 20.0 and tr is None:
        rclpy.spin_once(node, timeout_sec=0.2)
        try:
            tr = buf.lookup_transform("map", "base_link", Time())
        except Exception:  # noqa: BLE001
            pass
    if tr is None:
        print("[FAIL] нет TF map->base_link: локализация по маркерам не работает "
              "(не видны маркеры / карта не загружена / текстуры маркеров не распознаются)")
        return 2
    t = tr.transform.translation
    q = tr.transform.rotation
    est = (t.x, t.y, t.z)
    est_yaw = yaw_from_quat(q.x, q.y, q.z, q.w)
    print(f"локализация (TF map->base_link): x={est[0]:.2f} y={est[1]:.2f} z={est[2]:.2f} yaw={math.degrees(est_yaw):.0f} град")

    gt = gz_pose()
    if gt is None:
        print("[WARN] не удалось прочитать истинную позу из Gazebo (`gz topic -e -t /world/clover2_aruco/pose/info`).")
        print("       Проверьте вручную: до взлёта дрон стоит в (0, 0), yaw = +-180 град (так задан спавн).")
        return 1
    pos, yaw = gt
    print(f"истина (Gazebo, модель {MODEL}):   x={pos[0]:.2f} y={pos[1]:.2f} z={pos[2]:.2f} yaw={math.degrees(yaw):.0f} град")
    dxy = math.hypot(est[0] - pos[0], est[1] - pos[1])
    dyaw = abs(angle_diff(est_yaw, yaw))
    print(f"расхождение: {dxy:.2f} м по XY, {math.degrees(dyaw):.0f} град по yaw")
    ok = dxy < 0.35 and dyaw < math.radians(15)
    if ok:
        print("[OK] локализация совпадает с Gazebo: карта маркеров и текстуры в мире согласованы")
        return 0
    print("[FAIL] локализация не совпадает с Gazebo. Вероятная причина - ориентация текстур маркеров:")
    print("       подберите texture_rot90 (0..3) и texture_flip_h/v в config/arena.yaml, затем")
    print("       `bash 01_simulator_setup/setup_simulator.sh` и перезапустите симулятор.")
    print(f"       Подсказка: расхождение yaw ~ {math.degrees(angle_diff(est_yaw, yaw)):.0f} град.")
    return 1


if __name__ == "__main__":
    code = main()
    try:
        rclpy.shutdown()
    except Exception:  # noqa: BLE001
        pass
    sys.exit(code)
