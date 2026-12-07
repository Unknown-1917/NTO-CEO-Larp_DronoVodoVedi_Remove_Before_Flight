from __future__ import annotations

import argparse
import json
import math
import queue
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

from lep_common import GENERATED_DIR
from lep_common import tower_spec as TS
from lep_common.config import load_arena
import lep_logic as LG
import lep_perception as LP

import rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from rclpy.time import Time
from builtin_interfaces.msg import Time as TimeMsg
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger
import tf2_ros

from clover2 import Clover2
from clover2_fcu_bridge import (
    NavigationAbortedError,
    NavigationCanceledError,
    NavigationError,
    NavigationTimeoutError,
)

from lep_msgs.msg import Insulator, InsulatorArray

try:
    from sensor_msgs.msg import Range
except Exception:
    Range = None

try:
    from sensor_msgs.msg import LaserScan
except Exception:
    LaserScan = None

try:
    from mavros_msgs.msg import State
    from mavros_msgs.srv import CommandLong
except Exception:
    State = None
    CommandLong = None

try:
    from mavros_msgs.srv import SetMode
except Exception:
    SetMode = None

try:
    from geometry_msgs.msg import PoseStamped
except Exception:
    PoseStamped = None

NAN = float("nan")

class MissionAbort(Exception):

    def __init__(self, reason: str, message: str = ""):
        super().__init__(message or reason)
        self.reason = reason

def quat_to_matrix(q) -> np.ndarray:
    x, y, z, w = q
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    return np.array([
        [1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
        [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
        [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)],
    ])

def load_map_markers(path: Path) -> List[Tuple[float, float]]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    return [(float(m["pose"]["x"]), float(m["pose"]["y"])) for m in data["markers"]]

class Grabber:

    def __init__(self, node, base: str):
        qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
        self.bridge = CvBridge()
        self._cv = threading.Condition()
        self._msg: Optional[Image] = None
        self._seq = 0
        self.info: Optional[CameraInfo] = None
        node.create_subscription(Image, f"{base}/image_raw", self._on_img, qos)
        node.create_subscription(CameraInfo, f"{base}/camera_info", self._on_info, qos)

    def _on_img(self, msg: Image):
        with self._cv:
            self._msg = msg
            self._seq += 1
            self._cv.notify_all()

    def _on_info(self, msg: CameraInfo):
        self.info = msg

    def grab(self, timeout: float = 5.0):
        with self._cv:
            seq0 = self._seq
            if not self._cv.wait_for(lambda: self._seq > seq0, timeout):
                raise TimeoutError("нет кадров с камеры")
            msg = self._msg
        t0 = time.monotonic()
        while self.info is None and time.monotonic() - t0 < timeout:
            time.sleep(0.05)
        if self.info is None:
            raise TimeoutError("нет camera_info")
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        return bgr, msg.header, self.info

class SurveyNode:
    def __init__(self, args):
        self.a = args
        self.drone = Clover2("lep_survey")
        self.log = self.drone.get_logger()

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=20))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self.drone, spin_thread=False)

        self.main_cam = Grabber(self.drone, "/main_camera/camera")
        self.front_cam = Grabber(self.drone, "/front_camera/camera")

        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_ins = self.drone.create_publisher(InsulatorArray, "/insulators", latched)
        self.pub_status = self.drone.create_publisher(String, "/lep/status", 10)
        self.drone.create_service(Trigger, "/lep/start", lambda rq, rs: self._svc("start", rs))
        self.drone.create_service(Trigger, "/lep/stop", lambda rq, rs: self._svc("stop", rs))
        self.drone.create_service(Trigger, "/lep/kill", lambda rq, rs: self._svc("kill", rs))
        self.drone.create_timer(0.5, self._tick)

        self.markers_xy = load_map_markers(Path(args.map))
        self.arena = load_arena()
        self.detect_black_top = True
        self.use_plate_scan = False
        xs = [m[0] for m in self.markers_xy]
        ys = [m[1] for m in self.markers_xy]
        self.region = (min(xs) + 0.5, max(xs) - 0.5, min(ys) + 0.5, max(ys) - 0.5)

        self._lock = threading.RLock()
        self._cmds: "queue.Queue[str]" = queue.Queue()
        self._abort = threading.Event()
        self._abort_reason = "stop"
        self._task = None
        self._mission: Optional[threading.Thread] = None
        self._force_cli = None
        if CommandLong is not None:
            self._force_cli = self.drone.create_client(CommandLong, "/mavros/cmd/command")
        self._set_mode_cli = None
        if SetMode is not None:
            self._set_mode_cli = self.drone.create_client(SetMode, "/mavros/set_mode")
        self._fcu_state = None
        self._local_pose = None
        self._fcu_wait_enabled = State is not None
        if State is not None:
            self.drone.create_subscription(State, "/mavros/state", self._on_fcu_state, 10)
        if PoseStamped is not None:
            pose_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
            self.drone.create_subscription(PoseStamped, "/mavros/local_position/pose", self._on_local_pose, pose_qos)

        self._range_msg = None
        self._scan_msg = None
        self._range_points: List[Tuple[float, float, float]] = []
        if Range is not None:
            range_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
            for topic in ("/mavros/rangefinder_pub", "/rangefinder/range"):
                self.drone.create_subscription(Range, topic, self._on_range, range_qos)
        if LaserScan is not None:
            scan_qos = QoSProfile(depth=1, reliability=QoSReliabilityPolicy.BEST_EFFORT)
            self.drone.create_subscription(LaserScan, "/rangefinder/scan", self._on_scan, scan_qos)

        self.state = "idle"
        self.message = "Ожидание команды «Старт»"
        self.started_at: Optional[float] = None
        self.finished_at: Optional[float] = None
        self._reset_mission_data()

        threading.Thread(target=self._supervisor, daemon=True).start()
        self.log.info("lep_survey ready")

    def _reset_mission_data(self):
        with self._lock:
            self.dotmap = LG.DotMap()
            self.records: List[LG.TowerRecord] = []
            self.pending: List[LG.TowerHypothesis] = []
            self.rejected: List[Tuple[float, float]] = []
            self.next_id = 1
            self.pass_idx = 0
            self.start_xy = (0.0, 0.0)
            self.frame_counter = 0
            self._range_points = []

    @property
    def running(self) -> bool:
        return self._mission is not None and self._mission.is_alive()

    def _svc(self, cmd: str, rs):
        if cmd == "start" and self.running:
            rs.success, rs.message = False, "миссия уже выполняется"
        elif cmd in ("stop", "kill") and not self.running:
            rs.success, rs.message = False, "миссия не выполняется"
        else:
            self._cmds.put(cmd)
            rs.success, rs.message = True, cmd
        return rs

    def _supervisor(self):
        while True:
            cmd = self._cmds.get()
            try:
                if cmd == "start" and not self.running:
                    self._abort.clear()
                    self._mission = threading.Thread(target=self._run_mission, daemon=True)
                    self._mission.start()
                elif cmd == "stop" and self.running:
                    self.log.warn("СТОП: прерываю миссию и сажусь")
                    self._abort_reason = "stop"
                    self._abort.set()
                    self._cancel_task()
                elif cmd == "kill" and self.running:
                    self.log.error("KILL: прерываю миссию и дизармлю моторы")
                    self._abort_reason = "kill"
                    self._abort.set()
                    self._cancel_task()
                    self._force_disarm()
                    self.state, self.message = "killed", "Аварийное отключение моторов (kill switch)"
            except Exception as e:
                self.log.error(f"supervisor: {e}")

    def _cancel_task(self):
        t = self._task
        if t is not None:
            try:
                t.cancel()
            except Exception:
                pass

    def _force_disarm(self):
        ok = False
        if self._force_cli is not None and self._force_cli.wait_for_service(timeout_sec=1.0):
            req = CommandLong.Request()
            req.broadcast = False
            req.command = 400
            req.confirmation = 0
            req.param1 = 0.0
            req.param2 = 21196.0
            fut = self._force_cli.call_async(req)
            t0 = time.monotonic()
            while not fut.done() and time.monotonic() - t0 < 2.0:
                time.sleep(0.02)
            ok = fut.done() and fut.result() is not None and fut.result().success
        if not ok:
            try:
                self.drone.disarm()
            except Exception as e:
                self.log.error(f"disarm: {e}")
        for _ in range(3):
            try:
                if not self.drone.is_armed():
                    break
            except Exception:
                break
            time.sleep(0.2)
            try:
                self.drone.disarm()
            except Exception:
                pass

    def _rows(self):
        with self._lock:
            return LG.records_to_rows(self.records)

    def _publish_insulators(self):
        msg = InsulatorArray()
        msg.header.stamp = self.drone.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        for r in self._rows():
            m = Insulator()
            m.tower_id = int(r["tower_id"])
            m.tower_x = float(r["x"])
            m.tower_y = float(r["y"])
            m.number = int(r["number"])
            m.color = r["color"]
            m.state = r["state"]
            m.state_ru = r["state_ru"]
            m.observations = int(r["observations"])
            m.confidence = float(r["confidence"])
            msg.insulators.append(m)
        self.pub_ins.publish(msg)

    def _tick(self):
        self._publish_insulators()
        st = {
            "state": self.state,
            "message": self.message,
            "running": self.running,
            "pass": self.pass_idx,
            "elapsed": (time.monotonic() - self.started_at) if (self.started_at and self.running) else (
                (self.finished_at - self.started_at) if (self.started_at and self.finished_at) else 0.0),
            "start": {"x": self.start_xy[0], "y": self.start_xy[1]},
        }
        try:
            p = self.drone.get_position()
            st["drone"] = {"x": p.x, "y": p.y, "z": p.z, "yaw": p.yaw}
        except Exception:
            pass
        with self._lock:
            st["towers"] = [{"id": r.tower_id, "x": r.x, "y": r.y, "confirmed": r.face_confirmed,
                             "face": list(r.face) if r.face else None} for r in self.records]
            st["candidates"] = [{"x": h.x, "y": h.y, "axis": list(h.axis)} for h in self.pending]
            st["dots"] = [{"x": c.x, "y": c.y, "color": c.color, "n": c.n} for c in self.dotmap.clusters]
        self.pub_status.publish(String(data=json.dumps(st, ensure_ascii=False)))

    def _set(self, state: str, message: str):
        self.state, self.message = state, message
        self.log.info(f"[{state}] {message}")

    def _check(self):
        if self._abort.is_set():
            raise MissionAbort(self._abort_reason)

    def _sleep(self, sec: float):
        t_end = time.monotonic() + sec
        while time.monotonic() < t_end:
            self._check()
            time.sleep(0.05)

    def _nav(self, x=NAN, y=NAN, z=NAN, yaw=NAN, speed=None, frame="map", timeout=120.0):
        self._check()
        speed = speed if speed is not None else self.a.speed
        task = self.drone.navigate(frame_id=frame, x=x, y=y, z=z, yaw=yaw, speed=speed)
        self._task = task
        t0 = time.monotonic()
        try:
            while True:
                try:
                    return task.wait(timeout=0.2)
                except NavigationTimeoutError:
                    self._check_abort_cancel(task)
                    if time.monotonic() - t0 > timeout:
                        task.cancel()
                        raise MissionAbort("error", f"таймаут навигации ({x:.2f},{y:.2f},{z:.2f})")
                except NavigationCanceledError:
                    self._check()
                    raise MissionAbort("error", "навигация отменена")
        finally:
            self._task = None

    def _check_abort_cancel(self, task):
        if self._abort.is_set():
            try:
                task.cancel()
            except Exception:
                pass
            raise MissionAbort(self._abort_reason)

    def _pos(self):
        return self.drone.get_position("map")

    def _climb_here(self, z, speed=0.6):
        p = self._pos()
        if p.z < z - 0.3:
            self._nav(p.x, p.y, z, yaw=p.yaw, speed=speed)

    def _on_fcu_state(self, msg):
        self._fcu_state = msg

    def _on_local_pose(self, msg):
        self._local_pose = msg

    def _on_range(self, msg):
        self._range_msg = msg

    def _on_scan(self, msg):
        self._scan_msg = msg

    def _sample_height(self, x, y, z):
        dist = None
        msg = getattr(self, "_range_msg", None)
        if msg is not None:
            try:
                dist = float(msg.range)
            except Exception:
                dist = None
        if dist is None:
            scan = getattr(self, "_scan_msg", None)
            if scan is not None:
                vals = [float(r) for r in scan.ranges if math.isfinite(float(r)) and 0.0 < float(r) < 50.0]
                if vals:
                    dist = min(vals)
        if dist is None or not math.isfinite(dist) or dist <= 0.0:
            return
        h = float(z) - dist
        if -1.0 < h < 5.0:
            self._range_points.append((float(x), float(y), h))

    def _height_candidates(self):
        pts = [(x, y) for x, y, h in getattr(self, "_range_points", []) if h > 0.35]
        out = []
        for x, y in pts:
            if all(math.hypot(x - ox, y - oy) > 0.8 for ox, oy in out):
                out.append((x, y))
        return out

    def _wait_fcu(self, timeout=60.0):
        if not getattr(self, "_fcu_wait_enabled", False):
            return
        t0 = time.monotonic()
        state_since = None
        while time.monotonic() - t0 < timeout:
            self._check()
            s = getattr(self, "_fcu_state", None)
            if s is None or not s.connected or s.armed:
                state_since = None
                time.sleep(0.2)
                continue
            if state_since is None:
                state_since = time.monotonic()
            pose = getattr(self, "_local_pose", None)
            pose_ok = pose is not None and all(
                math.isfinite(v) for v in (pose.pose.position.x, pose.pose.position.y, pose.pose.position.z)
            )
            if pose_ok or time.monotonic() - state_since > 10.0:
                time.sleep(6.0)
                return
            time.sleep(0.2)
        raise MissionAbort("error", "FCU не готов: нет /mavros/state или дрон уже в полёте")

    def _ensure_flight_mode(self, timeout=10.0):
        s = getattr(self, "_fcu_state", None)
        if s is None:
            return
        mode = getattr(s, "mode", "")
        if mode not in ("AUTO.LAND", "AUTO.RTL", "AUTO.RETURN"):
            return
        if getattr(self, "_set_mode_cli", None) is None:
            return
        if not self._set_mode_cli.wait_for_service(timeout_sec=2.0):
            return
        req = SetMode.Request()
        req.base_mode = 0
        req.custom_mode = "POSCTL"
        self._set_mode_cli.call_async(req)
        self.log.info(f"PX4 {mode} -> POSCTL")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self._check()
            s = getattr(self, "_fcu_state", None)
            if s is not None and getattr(s, "mode", "") not in ("AUTO.LAND", "AUTO.RTL", "AUTO.RETURN"):
                return
            time.sleep(0.2)

    def _wait_pose(self, timeout=90.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self._check()
            try:
                return self._pos()
            except Exception:
                time.sleep(0.3)
        raise MissionAbort("error", "нет позиции дрона в TF (map->base_link): проверьте карту маркеров/локализацию")

    def _camera_view(self, grabber: Grabber, kind: str):
        bgr, header, info = grabber.grab()
        canonical = "main_camera_link" if kind == "down" else "front_camera_link"
        frames = [f for f in (header.frame_id, canonical) if f]
        T = None
        frame = canonical
        for attempt in range(8):
            for frame in frames:
                try:
                    t = Time.from_msg(header.stamp) if attempt < 6 else Time()
                    tr = self.tf_buffer.lookup_transform("map", frame, t)
                    q = tr.transform.rotation
                    v = tr.transform.translation
                    T = np.eye(4)
                    T[:3, :3] = quat_to_matrix((q.x, q.y, q.z, q.w))
                    T[:3, 3] = (v.x, v.y, v.z)
                    break
                except Exception:
                    continue
            if T is not None:
                break
            time.sleep(0.05)
        if T is None:
            raise RuntimeError(f"нет TF map->{'/'.join(frames)}")
        if kind == "down":
            expected = np.array([0.0, 0.0, -1.0])
        else:
            yaw = self._pos().yaw
            expected = np.array([math.cos(yaw), math.sin(yaw), 0.0])
        T, conv = LP.ensure_optical(T, expected)
        if conv != "optical" and not getattr(self, "_warned_" + kind, False):
            setattr(self, "_warned_" + kind, True)
            self.log.warn(f"camera {kind}: {conv}")
        K = np.array(info.k, dtype=float).reshape(3, 3)
        cam = LP.CameraView(K, T, int(info.width), int(info.height))
        return bgr, cam

    def _save(self, name: str, img: np.ndarray):
        if not self.a.save_frames:
            return
        d = Path(self.a.save_frames)
        d.mkdir(parents=True, exist_ok=True)
        self.frame_counter += 1
        cv2.imwrite(str(d / f"{self.frame_counter:04d}_{name}.png"), img)

    def _run_mission(self):
        self._reset_mission_data()
        self.started_at = time.monotonic()
        self.finished_at = None
        self._publish_insulators()
        reason = None
        try:
            self._mission_body()
            self._set("done", "Миссия завершена, дрон приземлился")
        except MissionAbort as ab:
            reason = ab.reason
            if ab.reason == "stop":
                self._set("landing", "Остановка: посадка на месте")
                self._safe_land()
                self._set("stopped", "Миссия остановлена оператором, дрон приземлился")
            elif ab.reason == "kill":
                self._set("killed", "Аварийное отключение моторов (kill switch)")
            else:
                self.log.error(f"mission: {ab}")
                self._set("landing", f"Ошибка: {ab}")
                self._safe_land()
                self._set("error", f"Ошибка: {ab}")
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._set("landing", f"Сбой: {e}")
            try:
                self._safe_land()
            finally:
                self._set("error", f"Сбой: {e}")
        finally:
            self.finished_at = time.monotonic()
            self._task = None

    def _safe_land(self, timeout: float = 45.0):
        self._abort.clear()
        try:
            self.drone.land()
        except Exception as e:
            self.log.error(f"land: {e}")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            try:
                if not self.drone.is_armed():
                    return
                if self._pos().z < 0.08:
                    time.sleep(1.0)
                    if not self.drone.is_armed() or self._pos().z < 0.08:
                        return
            except Exception:
                pass
            time.sleep(0.3)

    def _recover_fcu(self, timeout=40.0):
        try:
            self.drone.land()
        except Exception:
            pass
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            self._check()
            try:
                if not self.drone.is_armed():
                    break
            except Exception:
                break
            time.sleep(0.3)
        time.sleep(4.0)

    def _takeoff(self):
        a = self.a
        last = None
        for attempt in range(3):
            self._set("takeoff", "Ожидание FCU")
            self._wait_fcu()
            self._ensure_flight_mode()
            self._set("takeoff", "Взлёт")
            try:
                self._nav(0.0, 0.0, a.takeoff_rel, frame="base_link", speed=0.6)
                return
            except NavigationAbortedError as e:
                last = e
                self.log.warn(f"взлёт не удался ({e}), попытка {attempt + 1}")
                self._recover_fcu()
        raise MissionAbort("error", f"взлёт не удался: {last}")

    def _mission_body(self):
        a = self.a
        self._takeoff()
        p0 = self._wait_pose()
        self.start_xy = (p0.x, p0.y)
        self._nav(p0.x, p0.y, a.z_scan, yaw=0.0, speed=0.8)

        expected = a.towers
        if getattr(self, "use_plate_scan", False):
            self._scan_plates(expected)
            self._inspect_pending()
        else:
            for _ in range(len(self._passes())):
                self._scan_pass()
                self._finalize_hypotheses(expected)
                self._inspect_pending()
                if len([r for r in self.records if r.face_confirmed]) >= expected:
                    break
        confirmed = [r for r in self.records if r.face_confirmed]
        self.log.info(f"подтверждено опор: {len(confirmed)}/{expected}")

        self._set("return", "Возврат в точку старта")
        self._climb_here(a.z_transit)
        self._nav(self.start_xy[0], self.start_xy[1], a.z_transit, yaw=0.0, speed=0.9)
        self._nav(self.start_xy[0], self.start_xy[1], 1.0, yaw=0.0, speed=0.5)
        self._set("landing", "Посадка")
        self._safe_land()

    def _passes(self):
        a = self.a
        return [(a.z_scan, a.spacing, False), (a.z_scan - 1.0, a.spacing * 0.8, True)]

    def _scan_plates(self, expected: int):
        a = self.a
        z = 1.6
        self._set("scan", "Поиск опор по синим табличкам")
        self._climb_here(z)
        x0, x1, y0, y1 = self.region
        wps = LG.grid_waypoints(x0, x1, y0, y1, 4.0, False, self.start_xy)
        found: List[Tuple[float, float, Tuple[float, float]]] = []
        for i, (x, y) in enumerate(wps):
            self._check()
            for k in range(4):
                yaw = k * math.pi / 2.0
                self._nav(x, y, z, yaw=yaw, speed=0.6)
                self._sleep(0.25)
                for _ in range(2):
                    self._check()
                    try:
                        bgr, cam = self._camera_view(self.front_cam, "front")
                    except Exception as e:
                        self.log.warn(f"кадр передней камеры: {e}")
                        continue
                    for d in LP.find_plates_full(bgr, cam):
                        if all(math.hypot(d.x - fx, d.y - fy) > 0.8 for fx, fy, _ in found):
                            found.append((d.x, d.y, d.face))
                    self._save("plate_scan", bgr)
            self.message = f"Поиск табличек: точка {i + 1}/{len(wps)}, найдено опор: {len(found)}"
            if len(found) >= expected:
                break
        self.pending = [
            LG.TowerHypothesis(x, y, (-face[1], face[0]), 5, ("brown", "brown"))
            for x, y, face in found[:expected]
        ]
        self.log.info("кандидаты по табличкам: " + ", ".join(f"({h.x:.2f},{h.y:.2f})" for h in self.pending))

    def _scan_pass(self):
        passes = self._passes()
        if self.pass_idx >= len(passes):
            return
        z, spacing, shifted = passes[self.pass_idx]
        x0, x1, y0, y1 = self.region
        wps = LG.grid_waypoints(x0, x1, y0, y1, spacing, shifted, self.start_xy)
        self._set("scan", f"Обзор сверху, проход {self.pass_idx + 1}: {len(wps)} точек, высота {z:.1f} м")
        self._climb_here(z)
        for i, (x, y) in enumerate(wps):
            self._nav(x, y, z, yaw=0.0, speed=self.a.speed)
            self._sleep(self.a.settle_scan)
            self._capture_top(z)
            self._sample_height(x, y, z)
            self.message = (f"Обзор сверху, проход {self.pass_idx + 1}: точка {i + 1}/{len(wps)}, "
                            f"найдено опор: {len(self._current_hyps())}")
        self.pass_idx += 1

    def _capture_top(self, z):
        for _ in range(2):
            try:
                bgr, cam = self._camera_view(self.main_cam, "down")
            except Exception as e:
                self.log.warn(f"кадр нижней камеры: {e}")
                continue
            dots = LP.detect_top_dots(bgr, cam, markers_xy=self.markers_xy,
                                      include_black=getattr(self, "detect_black_top", True))
            with self._lock:
                self.dotmap.add_dots(dots)
            self._save("top", bgr)
            time.sleep(0.2)

    def _current_hyps(self) -> List[LG.TowerHypothesis]:
        with self._lock:
            hyps = LG.find_towers(self.dotmap.clusters)
        out = []
        zone = getattr(self, "arena", None)
        for h in hyps:
            if zone is not None and not zone.lep_zone.contains(h.x, h.y):
                continue
            if math.hypot(h.x - self.start_xy[0], h.y - self.start_xy[1]) < 2.0:
                continue
            if any(math.hypot(h.x - r.x, h.y - r.y) < 0.8 for r in self.records):
                continue
            if any(math.hypot(h.x - rx, h.y - ry) < 0.8 for rx, ry in self.rejected):
                continue
            if any(math.hypot(h.x - o.x, h.y - o.y) < 0.8 for o in out):
                continue
            out.append(h)
        return out

    def _enough(self) -> bool:
        hyps = [h for h in self._current_hyps() if h.score >= 3]
        have = len([r for r in self.records if r.face_confirmed])
        return len(hyps) + have >= self.a.towers

    def _finalize_hypotheses(self, expected: int):
        hyps = [h for h in self._current_hyps() if h.score >= 3]
        zone = getattr(self, "arena", None)
        for hx, hy in self._height_candidates():
            if zone is not None and not zone.lep_zone.contains(hx, hy):
                continue
            if any(math.hypot(hx - h.x, hy - h.y) < 0.8 for h in hyps):
                continue
            hyps.append(LG.TowerHypothesis(hx, hy, (1.0, 0.0), 10, ("black", "black")))
        have = len([r for r in self.records if r.face_confirmed])
        hyps.sort(key=lambda h: -h.score)
        hyps = hyps[: max(0, expected - have)] if expected else hyps
        sx, sy = self.start_xy
        hyps.sort(key=lambda h: math.hypot(h.x - sx, h.y - sy))
        with self._lock:
            self.pending = hyps
        self.log.info("кандидаты опор: " + ", ".join(f"({h.x:.2f},{h.y:.2f}) score={h.score}" for h in hyps))

    def _inspect_pending(self):
        todo = list(self.pending)
        for h in todo:
            self._check()
            self._inspect_tower(h)
            with self._lock:
                if h in self.pending:
                    self.pending.remove(h)

    def _line_dir(self, extra=None):
        pts = [(r.x, r.y) for r in self.records] + [(h.x, h.y) for h in self.pending]
        if extra is not None:
            pts.append(extra)
        uniq = []
        for p in pts:
            if not any(math.hypot(p[0] - q[0], p[1] - q[1]) < 0.5 for q in uniq):
                uniq.append(p)
        return LG.line_direction(uniq)

    def _goto_view(self, vx, vy, yaw):
        a = self.a
        self._climb_here(a.z_transit)
        self._nav(vx, vy, a.z_transit, yaw=yaw, speed=a.speed)
        self._nav(vx, vy, a.z_view, yaw=yaw, speed=0.4)
        self._sleep(a.settle_view)

    def _inspect_tower(self, h: LG.TowerHypothesis):
        a = self.a
        centre = [h.x, h.y]
        normal = h.normals[0]
        if len(self.records) >= 2:
            line = self._line_dir((h.x, h.y))
            normal = LG.refine_normal(normal, line)
        others = [(r.x, r.y) for r in self.records] + [(o.x, o.y) for o in self.pending if o is not h]
        self._set("inspect", f"Осмотр опоры ({h.x:.2f}, {h.y:.2f})")

        pos = self._pos()
        sides = [+1, -1]

        def dist_to(side):
            vx, vy, _ = LG.viewpoint(tuple(centre), normal, side, others)
            return math.hypot(vx - pos.x, vy - pos.y)

        sides.sort(key=dist_to)
        stored: List[Tuple[np.ndarray, LP.CameraView, int]] = []
        face_side = None
        plate_centres: List[Tuple[float, float]] = []
        plate_surfaces: List[Tuple[float, float]] = []

        for side in sides:
            vx, vy, yaw = LG.viewpoint(tuple(centre), normal, side, others)
            self._goto_view(vx, vy, yaw)
            n_side = (side * normal[0], side * normal[1])
            vis, frames = 0, 0
            centres = []
            for _ in range(a.view_frames):
                self._check()
                try:
                    bgr, cam = self._camera_view(self.front_cam, "front")
                except Exception as e:
                    self.log.warn(f"кадр передней камеры: {e}")
                    continue
                frames += 1
                pl = LP.find_plate(bgr, cam, tuple(centre), n_side)
                stored.append((bgr, cam, side))
                if pl.visible:
                    vis += 1
                    centres.append(pl.centre_xy)
                    if pl.surface_xy is not None:
                        plate_surfaces.append(pl.surface_xy)
                self._save(f"front_s{side}_{'plate' if pl.visible else 'noplate'}", bgr)
                time.sleep(0.25)
            self.log.info(f"сторона {side:+d}: табличка видна на {vis}/{frames} кадрах")
            if frames and vis >= max(2, math.ceil(0.4 * frames)) and face_side is None:
                face_side = side
                plate_centres = centres

        if face_side is None:
            self.log.warn(f"опора ({h.x:.2f},{h.y:.2f}): нет таблички")
            self.rejected.append((h.x, h.y))
            return

        pc = np.mean(np.array(plate_centres), axis=0)
        if math.hypot(pc[0] - centre[0], pc[1] - centre[1]) < 1.2:
            centre = [0.5 * centre[0] + 0.5 * float(pc[0]), 0.5 * centre[1] + 0.5 * float(pc[1])]
        face = (face_side * normal[0], face_side * normal[1])
        if plate_surfaces:
            ps = np.mean(np.array(plate_surfaces), axis=0)
            vx, vy = float(ps[0] - centre[0]), float(ps[1] - centre[1])
            n = math.hypot(vx, vy)
            if n > 0.05:
                face = (vx / n, vy / n)

        with self._lock:
            rec = LG.TowerRecord(self.next_id, centre[0], centre[1], face=face, face_confirmed=True)
            self.next_id += 1
            self.records.append(rec)
        self.log.info(f"опора #{rec.tower_id}: центр ({rec.x:.2f}, {rec.y:.2f}), лицо {math.degrees(math.atan2(face[1], face[0])):.0f}°")

        for bgr, cam, _side in stored:
            self._vote(rec, bgr, cam)
        self._publish_insulators()

        first = {n: (rec.decided(n) or (None, 0.0))[0] for n in TS.INSULATOR_NUMBERS}

        for _ in range(2):
            self._check()
            try:
                bgr, cam = self._camera_view(self.front_cam, "front")
            except Exception:
                continue
            self._vote(rec, bgr, cam)
            time.sleep(0.25)
        self._publish_insulators()

        second = {n: (rec.decided(n) or (None, 0.0))[0] for n in TS.INSULATOR_NUMBERS}
        agree = sum(1 for n in TS.INSULATOR_NUMBERS if first[n] is not None and first[n] == second[n])
        self.log.info(f"опора #{rec.tower_id}: проверка {agree}/4")

        if agree < 4 or any(rec.decided(n) is None for n in TS.INSULATOR_NUMBERS):
            self.log.warn(f"опора #{rec.tower_id}: повторный осмотр")
            self._orbit_tower(rec)

        desc = ", ".join(f"{n}:{(rec.decided(n) or ('?', 0))[0]}" for n in TS.INSULATOR_NUMBERS)
        self.log.info(f"опора #{rec.tower_id}: изоляторы {desc}")

    def _orbit_tower(self, rec: LG.TowerRecord):
        a = self.a
        for k in range(4):
            self._check()
            ang = k * math.pi / 2.0
            n = (math.cos(ang), math.sin(ang))
            vx = rec.x + n[0] * 1.6
            vy = rec.y + n[1] * 1.6
            yaw = math.atan2(-n[1], -n[0])
            self._goto_view(vx, vy, yaw)
            for _ in range(3):
                self._check()
                try:
                    bgr, cam = self._camera_view(self.front_cam, "front")
                except Exception:
                    continue
                self._vote(rec, bgr, cam)
                time.sleep(0.2)
            self._publish_insulators()

    def _vote(self, rec: LG.TowerRecord, bgr, cam):
        obs = LP.classify_slots(bgr, cam, (rec.x, rec.y), rec.face)
        with self._lock:
            for n, o in obs.items():
                if o.color is not None and o.confidence > 0.2:
                    rec.add_vote(n, o.color, o.confidence)

def parse_args():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--map", default=str(GENERATED_DIR / "aruco_map.yaml"), help="карта ArUco (та же, что у симулятора)")
    ap.add_argument("--autostart", action="store_true", help="начать миссию сразу после запуска ноды")
    ap.add_argument("--towers", type=int, default=3, help="сколько опор ожидается (по условию - 3)")
    ap.add_argument("--z-scan", type=float, default=3.4, help="высота обзора сверху, м")
    ap.add_argument("--z-transit", type=float, default=2.6, help="высота перелётов между опорами, м")
    ap.add_argument("--z-view", type=float, default=1.0, help="высота съёмки передней камерой, м")
    ap.add_argument("--spacing", type=float, default=2.6, help="шаг сетки обзора сверху, м")
    ap.add_argument("--speed", type=float, default=0.9, help="крейсерская скорость, м/с (предел навигации 1.0)")
    ap.add_argument("--takeoff-rel", type=float, default=1.2, help="высота первого подъёма (относительно земли), м")
    ap.add_argument("--settle-scan", type=float, default=0.8, help="пауза гашения скорости при обзоре, с")
    ap.add_argument("--settle-view", type=float, default=1.5, help="пауза перед съёмкой передней камерой, с")
    ap.add_argument("--view-frames", type=int, default=6, help="кадров передней камеры на одну сторону")
    ap.add_argument("--save-frames", default=None, help="папка для сохранения кадров (отладка)")
    return ap.parse_args()

def main():
    args = parse_args()
    node = SurveyNode(args)
    if args.autostart:
        time.sleep(2.0)
        node._cmds.put("start")
    try:
        while rclpy.ok():
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass

if __name__ == "__main__":
    main()
