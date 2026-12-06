#!/usr/bin/env python3
"""Сквозная проверка логики миссии БЕЗ ROS и Gazebo.

ROS-модули подменяются заглушками, дрон «телепортируется» в целевые точки (с шумом позиции),
а кадры камер рисуются синтетически по эталону мира (тесты видят эталон, сама нода — нет).
Проверяется: обзор сверху → кандидаты → осмотр с двух сторон → таблички → нумерация/цвета →
возврат. Сравнение результата с эталоном. Запуск:

    python3 04_survey_node/tests/test_mission_sim.py [--seeds 5]
"""

from __future__ import annotations

import argparse
import math
import random
import sys
import threading
import types
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "04_survey_node"))
sys.path.insert(0, str(ROOT / "03_world_generation"))
sys.path.insert(0, str(Path(__file__).resolve().parent))


# ------------------------------- заглушки ROS -------------------------------- #
def _mod(name, **attrs):
    m = types.ModuleType(name)
    m.__dict__.update(attrs)
    sys.modules[name] = m
    return m


class _Any:
    def __init__(self, *a, **k):
        pass

    def __getattr__(self, item):
        return _Any()

    def __call__(self, *a, **k):
        return _Any()


_mod("rclpy", ok=lambda: True, init=lambda *a, **k: None)
_mod("rclpy.duration", Duration=_Any)
_mod("rclpy.qos", QoSProfile=_Any, QoSReliabilityPolicy=_Any(), QoSDurabilityPolicy=_Any())
_mod("rclpy.time", Time=_Any)
_mod("builtin_interfaces")
_mod("builtin_interfaces.msg", Time=_Any)
_mod("cv_bridge", CvBridge=_Any)
_mod("sensor_msgs")
_mod("sensor_msgs.msg", CameraInfo=_Any, Image=_Any)
_mod("std_msgs")
_mod("std_msgs.msg", String=_Any)
_mod("std_srvs")
_mod("std_srvs.srv", Trigger=_Any)
_mod("tf2_ros", Buffer=_Any, TransformListener=_Any)
_mod("clover2", Clover2=_Any)
_mod("clover2_fcu_bridge", NavigationCanceledError=Exception, NavigationError=Exception,
     NavigationTimeoutError=TimeoutError)


class _Msg:
    def __init__(self):
        self.header = types.SimpleNamespace(stamp=None, frame_id="")
        self.insulators = []


_mod("lep_msgs")
_mod("lep_msgs.msg", Insulator=_Msg, InsulatorArray=_Msg)
_mod("mavros_msgs")
_mod("mavros_msgs.srv", CommandLong=_Any)

import survey_node as SN  # noqa: E402
import test_perception as TP  # noqa: E402
from lep_common import tower_spec as TS  # noqa: E402
from lep_common.config import load_arena  # noqa: E402


# ------------------------------- фейковый дрон -------------------------------- #
class FakeLog:
    def __init__(self, verbose):
        self.verbose = verbose

    def info(self, m):
        if self.verbose:
            print("   [info]", m)

    warn = error = info


class Pos:
    def __init__(self, x, y, z, yaw):
        self.x, self.y, self.z, self.yaw = x, y, z, yaw


class FakeDrone:
    def __init__(self):
        self.p = Pos(0.0, 0.0, 0.1, 0.0)
        self.armed = True

    def get_position(self, frame="map"):
        return self.p

    def land(self):
        self.p.z = 0.0
        self.armed = False
        return True

    def is_armed(self):
        return self.armed


def run(seed, verbose=False):
    arena = load_arena()
    rng = random.Random(seed)
    layout = None
    while layout is None:
        layout = TP.gw.try_layout(rng, arena, 2.0, "random", 0.08, TP.gw.START_CLEARANCE)
    colors = TP.gw.assign_colors(rng)
    desc = TP.gw.build_description(layout, colors, arena, seed)

    node = SN.SurveyNode.__new__(SN.SurveyNode)
    node.a = SN.parse_args.__wrapped__([]) if hasattr(SN.parse_args, "__wrapped__") else None
    if node.a is None:
        old = sys.argv
        sys.argv = ["x"]
        node.a = SN.parse_args()
        sys.argv = old
    node.main_cam = node.front_cam = None
    node.log = FakeLog(verbose)
    node.drone = FakeDrone()
    node._lock = threading.RLock()
    node._abort = threading.Event()
    node._abort_reason = "stop"
    node._task = None
    node._mission = None
    node.markers_xy = [(m["x"], m["y"]) for m in arena.markers()]
    xs = [m[0] for m in node.markers_xy]
    ys = [m[1] for m in node.markers_xy]
    node.region = (min(xs) + 0.5, max(xs) - 0.5, min(ys) + 0.5, max(ys) - 0.5)
    node.state, node.message = "idle", ""
    node.started_at = node.finished_at = None
    node.save = lambda *a, **k: None
    node._reset_mission_data()
    published = []
    node.pub_ins = types.SimpleNamespace(publish=lambda m: published.append(m))
    node.drone.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: None))
    node._save = lambda *a, **k: None

    trace = {"max_z": 0.0, "landings": 0, "legs": 0, "min_clear": 9.0}
    towers_xy = [(t["x"], t["y"]) for t in desc["towers"]]

    def fake_nav(x=float("nan"), y=float("nan"), z=float("nan"), yaw=float("nan"), speed=None, frame="map", timeout=0):
        p = node.drone.p
        if frame == "base_link":
            z = p.z + (0 if math.isnan(z) else z)
            x, y = p.x, p.y
        nx = p.x if math.isnan(x) else x
        ny = p.y if math.isnan(y) else y
        nz = p.z if math.isnan(z) else z
        # безопасность: на малой высоте нельзя оказаться рядом с опорой
        if nz < 1.7:
            for tx, ty in towers_xy:
                d = math.hypot(nx - tx, ny - ty)
                trace["min_clear"] = min(trace["min_clear"], d)
        node.drone.p = Pos(nx + rng.uniform(-0.06, 0.06), ny + rng.uniform(-0.06, 0.06), nz,
                           p.yaw if math.isnan(yaw) else yaw + rng.uniform(-0.03, 0.03))
        trace["max_z"] = max(trace["max_z"], nz)
        trace["legs"] += 1

    node._nav = fake_nav
    node._sleep = lambda s: None
    SN.time.sleep = lambda s: None

    img = np.zeros((TP.H, TP.W, 3), np.uint8)

    def fake_cam(grabber, kind):
        p = node.drone.p
        if kind == "down":
            cam = TP.cam_down(p.x, p.y, p.z)
            TP.draw_world(img, cam, desc, arena, top=True)
        else:
            cam = TP.cam_front(p.x + 0.085 * math.cos(p.yaw), p.y + 0.085 * math.sin(p.yaw), p.z - 0.0085, p.yaw)
            TP.draw_world(img, cam, desc, arena)
        return img.copy(), cam

    node._camera_view = fake_cam
    node._publish_insulators = lambda: None

    node.a.spacing = 2.6
    node._mission_body()

    # --- сравнение с эталоном
    errs = []
    recs = [r for r in node.records if r.face_confirmed]
    if len(recs) != 3:
        errs.append(f"подтверждено опор: {len(recs)}")
    for r in recs:
        best = min(desc["towers"], key=lambda t: math.hypot(t["x"] - r.x, t["y"] - r.y))
        d = math.hypot(best["x"] - r.x, best["y"] - r.y)
        if d > 0.15:
            errs.append(f"опора {r.tower_id}: центр ошибся на {d:.2f} м")
        f_true = np.array(best["face_direction"])
        if float(np.dot(f_true, r.face)) < 0.95:
            errs.append(f"опора {r.tower_id}: лицевая сторона определена неверно")
        for ins in best["insulators"]:
            dec = r.decided(ins["number"])
            if dec is None or dec[0] != ins["color"]:
                errs.append(f"опора {r.tower_id} изолятор {ins['number']}: {dec} вместо {ins['color']}")
    if node.drone.p.z > 0.05 or math.hypot(node.drone.p.x - node.start_xy[0], node.drone.p.y - node.start_xy[1]) > 0.3:
        errs.append("посадка не в точке старта")
    ids = sorted(r.tower_id for r in recs)
    if ids != list(range(1, len(recs) + 1)):
        errs.append(f"id опор: {ids}")
    if trace["min_clear"] < 0.95:
        errs.append(f"дрон был слишком близко к опоре: {trace['min_clear']:.2f} м")
    if verbose or errs:
        print(f"seed {seed}: легов {trace['legs']}, проходов {node.pass_idx}, мин. расстояние до опоры {trace['min_clear']:.2f}")
    return errs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seeds", type=int, default=4)
    ap.add_argument("--verbose", action="store_true")
    a = ap.parse_args()
    bad = 0
    for s in range(a.seeds):
        e = run(s, a.verbose)
        for x in e:
            print("   -", x)
        bad += bool(e)
    print(f"Итого: {a.seeds - bad}/{a.seeds} миссий без ошибок")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
