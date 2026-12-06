#!/usr/bin/env python3
"""Веб-интерфейс обследования ЛЭП.

    python3 05_web_app/server.py            # http://localhost:8080
    python3 05_web_app/server.py --port 8090
    python3 05_web_app/server.py --demo     # без ROS: имитация миссии по world_description.json

Кнопки «Старт / Стоп / Kill switch» вызывают сервисы ноды обследования
(/lep/start, /lep/stop, /lep/kill). Карта и список автоматически обновляются:
подписка на /insulators и /lep/status, обновление страницы — 2 раза в секунду.

Только стандартная библиотека Python + rclpy (в режиме --demo ROS не нужен).
"""

from __future__ import annotations

import argparse
import json
import math
import random
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from lep_common import GENERATED_DIR  # noqa: E402

STATIC = HERE / "static"
MIME = {".html": "text/html; charset=utf-8", ".js": "application/javascript; charset=utf-8",
        ".css": "text/css; charset=utf-8", ".json": "application/json; charset=utf-8",
        ".svg": "image/svg+xml", ".png": "image/png", ".ico": "image/x-icon"}


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.status: dict = {}
        self.status_time = 0.0
        self.insulators: list = []
        self.ins_time = 0.0
        self.trail: list = []
        self.ros_ok = False
        self.last_cmd = ""

    def snapshot(self):
        with self.lock:
            age = time.time() - self.status_time if self.status_time else None
            return {
                "status": self.status,
                "status_age": age,
                "insulators": self.insulators,
                "trail": self.trail[-600:],
                "connected": age is not None and age < 3.0,
                "ros": self.ros_ok,
                "server_time": time.time(),
                "last_cmd": self.last_cmd,
            }


SHARED = Shared()


# --------------------------------------------------------------------------- #
# ROS
# --------------------------------------------------------------------------- #
class RosBridge:
    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSDurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from lep_msgs.msg import InsulatorArray

        self.rclpy = rclpy
        rclpy.init()
        self.node = Node("lep_web")
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(InsulatorArray, "/insulators", self._on_ins, latched)
        self.node.create_subscription(String, "/lep/status", self._on_status, 10)
        self.Trigger = Trigger
        self.clients = {n: self.node.create_client(Trigger, f"/lep/{n}") for n in ("start", "stop", "kill")}
        SHARED.ros_ok = True
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_ins(self, msg):
        rows = [{"tower_id": m.tower_id, "x": m.tower_x, "y": m.tower_y, "number": m.number,
                 "color": m.color, "state": m.state, "state_ru": m.state_ru,
                 "observations": m.observations, "confidence": round(float(m.confidence), 3)}
                for m in msg.insulators]
        with SHARED.lock:
            SHARED.insulators = rows
            SHARED.ins_time = time.time()

    def _on_status(self, msg):
        try:
            st = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        with SHARED.lock:
            SHARED.status = st
            SHARED.status_time = time.time()
            el = float(st.get("elapsed", 0.0))
            if st.get("running") and el + 0.5 < getattr(self, "_last_elapsed", 0.0):
                SHARED.trail = []          # началась новая миссия
            self._last_elapsed = el
            d = st.get("drone")
            if d and st.get("running"):
                if not SHARED.trail or math.hypot(SHARED.trail[-1][0] - d["x"], SHARED.trail[-1][1] - d["y"]) > 0.05:
                    SHARED.trail.append([d["x"], d["y"]])

    def call(self, name: str):
        cli = self.clients[name]
        if not cli.wait_for_service(timeout_sec=1.0):
            return False, "нода обследования не запущена (нет сервиса /lep/%s)" % name
        fut = cli.call_async(self.Trigger.Request())
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 3.0:
            time.sleep(0.02)
        if not fut.done():
            return False, "нет ответа от ноды"
        r = fut.result()
        return bool(r.success), r.message


# --------------------------------------------------------------------------- #
# Демо-режим (без ROS)
# --------------------------------------------------------------------------- #
class Demo:
    """Имитация миссии по эталону мира — только для проверки интерфейса."""

    def __init__(self):
        self.t0 = None
        self.stop_flag = False
        self.kill_flag = False
        self.running = False
        self.thread = None
        SHARED.ros_ok = False

    def _world(self):
        p = GENERATED_DIR / "world_description.json"
        return json.loads(p.read_text(encoding="utf-8")) if p.exists() else None

    def call(self, name):
        if name == "start":
            if self.running:
                return False, "уже выполняется"
            self.stop_flag = self.kill_flag = False
            self.thread = threading.Thread(target=self._run, daemon=True)
            self.thread.start()
            return True, "start"
        if not self.running:
            return False, "миссия не выполняется"
        if name == "stop":
            self.stop_flag = True
        else:
            self.kill_flag = True
        return True, name

    def _publish(self, state, msg, drone=None, towers=(), cands=(), rows=()):
        st = {"state": state, "message": msg, "running": self.running, "pass": 1,
              "elapsed": time.time() - self.t0 if self.t0 else 0, "start": {"x": 0, "y": 0},
              "towers": list(towers), "candidates": list(cands), "dots": []}
        if drone:
            st["drone"] = drone
        with SHARED.lock:
            SHARED.status = st
            SHARED.status_time = time.time()
            SHARED.insulators = list(rows)
            if drone:
                SHARED.trail.append([drone["x"], drone["y"]])

    def idle_loop(self):
        while True:
            if not self.running:
                self._publish("idle", "Демо: ожидание команды «Старт»")
            time.sleep(0.5)

    def _run(self):
        w = self._world()
        self.running = True
        self.t0 = time.time()
        SHARED.trail = []
        x, y, z, yaw = 0.0, 0.0, 0.0, 0.0
        towers, rows = [], []
        try:
            def fly(tx, ty, tz, secs, state, msg):
                nonlocal x, y, z
                n = max(1, int(secs * 5))
                x0, y0, z0 = x, y, z
                for i in range(n):
                    if self.kill_flag or self.stop_flag:
                        raise RuntimeError
                    f = (i + 1) / n
                    x, y, z = x0 + (tx - x0) * f, y0 + (ty - y0) * f, z0 + (tz - z0) * f
                    self._publish(state, msg, {"x": x, "y": y, "z": z, "yaw": yaw}, towers, [], rows)
                    time.sleep(0.2)
            fly(0, 0, 3.0, 2, "takeoff", "Взлёт")
            if w:
                for t in w["towers"]:
                    fly(t["x"], t["y"], 3.4, 3, "scan", "Обзор сверху")
                    fly(t["x"] + t["face_direction"][0] * 1.2, t["y"] + t["face_direction"][1] * 1.2, 1.0, 3,
                        "inspect", f"Осмотр опоры {t['id']}")
                    towers.append({"id": t["id"], "x": t["x"], "y": t["y"], "confirmed": True,
                                   "face": t["face_direction"]})
                    for ins in t["insulators"]:
                        rows.append({"tower_id": t["id"], "x": t["x"], "y": t["y"], "number": ins["number"],
                                     "color": ins["color"], "state": ins["state"], "state_ru": ins["state_ru"],
                                     "observations": 6, "confidence": 1.0})
                        self._publish("inspect", f"Осмотр опоры {t['id']}", {"x": x, "y": y, "z": z, "yaw": yaw},
                                      towers, [], rows)
                        time.sleep(0.4)
            fly(0, 0, 2.0, 3, "return", "Возврат в точку старта")
            fly(0, 0, 0.0, 2, "landing", "Посадка")
            self.running = False
            self._publish("done", "Миссия завершена, дрон приземлился", {"x": 0, "y": 0, "z": 0, "yaw": 0}, towers, [], rows)
        except RuntimeError:
            if self.kill_flag:
                self.running = False
                self._publish("killed", "Аварийное отключение моторов (kill switch)",
                              {"x": x, "y": y, "z": 0.0, "yaw": yaw}, towers, [], rows)
            else:
                fly_t = 6
                for i in range(fly_t):
                    z = max(0.0, z * 0.5)
                    self._publish("landing", "Остановка: посадка", {"x": x, "y": y, "z": z, "yaw": yaw}, towers, [], rows)
                    time.sleep(0.3)
                self.running = False
                self._publish("stopped", "Миссия остановлена оператором", {"x": x, "y": y, "z": 0.0, "yaw": yaw},
                              towers, [], rows)
        finally:
            self.running = False


# --------------------------------------------------------------------------- #
# HTTP
# --------------------------------------------------------------------------- #
def load_world_payload():
    out = {"world": None, "markers": [], "arena": None, "world_mtime": 0}
    wd = GENERATED_DIR / "world_description.json"
    if wd.exists():
        out["world"] = json.loads(wd.read_text(encoding="utf-8"))
        out["world_mtime"] = wd.stat().st_mtime
    mp = GENERATED_DIR / "aruco_map.yaml"
    if mp.exists():
        import yaml
        data = yaml.safe_load(mp.read_text(encoding="utf-8"))
        out["markers"] = [{"id": m["id"], "x": m["pose"]["x"], "y": m["pose"]["y"]} for m in data["markers"]]
        out["marker_size"] = data.get("default_size", 0.36)
    return out


class Handler(BaseHTTPRequestHandler):
    backend = None

    def log_message(self, fmt, *args):  # тише в консоли
        pass

    def _send(self, code, body: bytes, ctype="application/json; charset=utf-8"):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/api/state":
            return self._send(200, json.dumps(SHARED.snapshot(), ensure_ascii=False).encode("utf-8"))
        if path == "/api/world":
            return self._send(200, json.dumps(load_world_payload(), ensure_ascii=False).encode("utf-8"))
        if path == "/":
            path = "/index.html"
        f = (STATIC / path.lstrip("/")).resolve()
        if STATIC.resolve() in f.parents and f.is_file():
            return self._send(200, f.read_bytes(), MIME.get(f.suffix, "application/octet-stream"))
        self._send(404, b"not found", "text/plain; charset=utf-8")

    def do_POST(self):
        path = urlparse(self.path).path
        if path in ("/api/start", "/api/stop", "/api/kill"):
            name = path.rsplit("/", 1)[1]
            ok, msg = self.backend.call(name)
            SHARED.last_cmd = f"{name}: {'OK' if ok else 'ошибка'} — {msg}"
            return self._send(200, json.dumps({"ok": ok, "message": msg}, ensure_ascii=False).encode("utf-8"))
        self._send(404, b"{}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--demo", action="store_true", help="без ROS: имитация миссии по эталону мира")
    args = ap.parse_args()

    if args.demo:
        backend = Demo()
        threading.Thread(target=backend.idle_loop, daemon=True).start()
        print("[web] ДЕМО-режим (без ROS)")
    else:
        backend = RosBridge()
    Handler.backend = backend
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"[web] http://localhost:{args.port}  (Ctrl+C — выход)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
