"""Simulation backend that serves the OFFICIAL Odin-Nav-Stack2 Web Console.

This server implements the exact same HTTP API contract as ONS2's
`web_console/server.py`, so the unmodified official front-end
(`vendor/web_console/static/index.html`) works as-is. Instead of ROS topics,
the API is backed by the in-process city-delivery simulation.

Run:  python sim_server.py --port 18090
"""
import argparse
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

from sim.city import CityMap
from sim.world import DeliveryWorld, Order

API_VERSION = 2
STATIC_INDEX = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "vendor", "web_console", "static", "index.html")
MAP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "maps")


class ConsoleHub:
    """Thread-safe state hub mirroring ONS2 MonitorStateHub, backed by sim."""

    def __init__(self, speed=1.0):
        self.map = CityMap()
        self.world = DeliveryWorld(self.map)
        self.speed = speed
        self.lock = threading.RLock()
        self.map_png = self.map.occupancy_png()
        self.map_meta = {
            "version": 1,
            "width": self.map.width, "height": self.map.height,
            "resolution": self.map.resolution,
            "origin": {"x": 0.0, "y": 0.0},
        }
        # Export ROS-standard map files once.
        self.map.write_map_files(MAP_DIR, "city_block")
        self.pgm_path = os.path.join(MAP_DIR, "city_block.pgm")
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        dt = 1.0 / 30.0
        prev = time.perf_counter()
        while self.running:
            now = time.perf_counter()
            elapsed = min(now - prev, 0.1)
            prev = now
            with self.lock:
                steps = max(1, int(round(self.speed)))
                for _ in range(steps):
                    self.world.step(dt * self.speed / steps)
            time.sleep(0.005)

    # ---- state snapshot (ONS2 /api/state) -------------------------------
    def get_snapshot(self):
        with self.lock:
            s = self.world.snapshot()
            pose = s["pose"]
            mission = s["mission"]
            biz = s["business"]
            return {
                "ok": True,
                "api_version": API_VERSION,
                "server_time": time.time(),
                "uptime_sec": round(time.time() - self.world.started_at, 1),
                "pose": pose,
                "map": self.map_meta,
                "mission": mission,
                "navigation": s["navigation"],
                "sensing": s["sensing"],
                "safety": {
                    "alarm": False, "alarm_message": "正常", "buzzer_muted": False,
                    "force_monitor": False, "window_sec": 30, "stall_radius_m": 0.2,
                },
                "camera": {
                    "enabled": False, "frame_seq": 0, "fps": 0,
                    "topic": "/odin1/image/compressed", "frame_age_sec": None,
                    "frame_size_bytes": 0,
                },
                "intercom": {"presets": [], "last_error": None},
                "control": {
                    "estop_locked": self.world.estop,
                    "teleop_active": self.world.teleop_active,
                },
                "system_health": {
                    "source": "Odin1 (single sensor)",
                    "robot": "Coco-style delivery robot 800x550x700mm",
                    "delivery": biz,
                },
            }

    # ---- mission control -------------------------------------------------
    def mission_start(self, waypoints, loop=False, temporary=False):
        with self.lock:
            return self.world.start_mission(waypoints, loop, temporary)

    def mission_command(self, action):
        with self.lock:
            return self.world.mission_command(action)

    def nav_command(self, action):
        # ONS2 routes e-stop through /api/nav/command as well.
        if action in ("reset_hidden_state", "reset_memory", "reset_sru"):
            self.world.sru.reset()
            return {"ok": True, "message": "SRU 循环记忆已复位"}
        if action in ("estop", "emergency_stop"):
            self.world.estop = True
            return {"ok": True, "message": "急停已锁定"}
        if action in ("release_estop", "resume"):
            self.world.estop = False
            return {"ok": True, "message": "急停已解除"}
        return self.mission_command(action)

    def teleop_control(self, active, resume_navigation=False):
        with self.lock:
            self.world.teleop_active = bool(active)
            if not active:
                self.world.teleop_cmd = [0, 0, 0]
            return {"ok": True, "teleop_active": self.world.teleop_active}

    def teleop_cmd_vel(self, vx, vy, vyaw):
        with self.lock:
            self.world.teleop_cmd = [vx, vy, vyaw]
            return {"ok": True}

    def stack_start(self, map_name, navigation_mode, planner="neupan", sru_policy="main"):
        with self.lock:
            # "Starting the stack" = enable auto order dispatch + clear e-stop.
            self.world.estop = False
            self.world.auto_mode = True
            planner_res = self.world.set_planner(planner, sru_policy)
            mode_res = self.world.set_nav_mode(navigation_mode)
            return {
                "ok": True,
                "message": "导航栈已启动：{} / {} / {}".format(
                    planner_res["planner"], planner_res["sru_policy"], mode_res["mode"]),
            }

    def stack_stop(self):
        with self.lock:
            self.world.auto_mode = False
            return {"ok": True, "message": "导航栈已停止"}

    def stack_state(self):
        # Match the official ONS2 /api/stack/state contract consumed by the
        # unmodified web_console front-end (maps/sru_policies are objects).
        running = self.world.auto_mode and not self.world.estop
        return {
            "ok": True,
            "state": "running" if running else "stopped",
            "tmux": True,
            "running": running,
            "active_map": "city_block",
            "maps": [{"name": "city_block", "reloc": False}],
            "modes": ["replan_periodic", "escape", "neupan_only"],
            "planners": ["neupan", "sru"],
            "sru_policies": [
                {"name": "main", "available": True},
                {"name": "conservative", "available": True},
            ],
            "active_planner": self.world.planner,
            "active_sru_policy": self.world.sru_policy,
            "active_mode": self.world.nav_mode,
            "log": [
                "[OK] map_server: city_block.pgm",
                "[OK] odin1 depth: single forward sensor",
                "[OK] local planner: {}".format(self.world.planner),
            ],
        }

    def safety_control(self, req):
        return {"ok": True, "safety": self.get_snapshot()["safety"]}

    # ---- semantic 3D city metadata for the /city3d view ------------------
    def city_snapshot(self):
        with self.lock:
            m = self.world.m
            return {
                "ok": True,
                "resolution": m.resolution,
                "width_m": m.width * m.resolution,
                "height_m": m.height * m.resolution,
                "h_roads": list(m.h_roads),
                "v_roads": list(m.v_roads),
                "lane_offset": m.lane_offset,
                "buildings": [dict(b) for b in m.buildings],
                "crosswalks": [dict(c) for c in m.crosswalks],
                "traffic_lights": self.world.traffic.lights_state(self.world.sim_time),
                "static_obstacles": [dict(o) for o in m.static_obstacles],
                "landmarks": {k: list(v) for k, v in m.landmarks.items()},
                "robot_dimensions": {"length": 0.80, "width": 0.55, "height": 0.70},
            }

    def task_api(self, req):
        with self.lock:
            action = req.get("action", "")
            w = self.world
            if action == "add":
                try:
                    task = w.add_task(req["x"], req["y"],
                                      req.get("kind", "POINT"), req.get("name", ""))
                except (KeyError, TypeError, ValueError):
                    return {"ok": False, "message": "x/y 参数无效"}
                return {"ok": True, "task": task, "queue": w.task_list()}
            if action == "list":
                return {"ok": True, **w.task_list()}
            if action == "remove":
                return w.remove_task(req.get("id", ""))
            if action == "clear":
                return w.clear_tasks()
            return {"ok": False, "message": "未知任务操作"}

    def topic_types(self):
        return {"/map": ["nav_msgs/OccupancyGrid"],
                "/odin1/odometry": ["nav_msgs/Odometry"],
                "/cmd_vel": ["geometry_msgs/Twist"],
                "/waypoint_manager/status": ["std_msgs/String"]}

    # ---- custom delivery-order API (extension, does not alter official UI) --
    def order_api(self, action):
        with self.lock:
            w = self.world
            if action == "new":
                o = w.generate_order()
                return {"ok": True, "order": o.to_dict()}
            if action == "dispatch":
                pending = [o for o in w.orders if o.status == "PENDING"]
                if not pending:
                    pending = [w.generate_order()]
                w.dispatch_order(pending[-1])
                return {"ok": True, "message": "已派单"}
            if action == "auto_on":
                w.auto_mode = True
                return {"ok": True, "message": "自动接单已开启"}
            if action == "auto_off":
                w.auto_mode = False
                return {"ok": True, "message": "自动接单已关闭"}
            if action == "auto_toggle":
                w.auto_mode = not w.auto_mode
                return {"ok": True, "message": "自动接单：" + ("开" if w.auto_mode else "关")}
            return {"ok": False, "message": "未知订单操作"}


def make_handler(hub):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def log_message(self, *args):
            pass

        def _send(self, status, body, ctype, headers=()):
            self.send_response(status)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Content-Length", str(len(body)))
            for k, v in headers:
                self.send_header(k, v)
            self.end_headers()
            if self.command != "HEAD":
                self.wfile.write(body)

        def _json(self, payload, status=200):
            self._send(status, json.dumps(payload, ensure_ascii=False).encode("utf-8"),
                       "application/json; charset=utf-8")

        def _body(self):
            n = int(self.headers.get("Content-Length", "0") or "0")
            return self.rfile.read(n) if n > 0 else b"{}"

        def do_GET(self):
            p = urlparse(self.path).path
            if p in ("/", "/index.html"):
                with open(STATIC_INDEX, "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if p == "/api/state":
                return self._json(hub.get_snapshot())
            if p == "/api/map.png":
                return self._send(200, hub.map_png, "image/png",
                                  [("ETag", '"{}"'.format(hub.map_meta["version"]))])
            if p == "/api/stack/state":
                return self._json(hub.stack_state())
            if p == "/api/city":
                return self._json(hub.city_snapshot())
            if p == "/api/record/state":
                return self._json({"ok": True, "recording": False, "presets": {}})
            if p == "/api/record/topics":
                return self._json({"topics": []})
            if p == "/api/camera/frame.jpg":
                return self._send(204, b"", "image/jpeg")
            if p in ("/api/camera/stream.mjpg",):
                self.send_response(204)
                self.end_headers()
                return
            if p in ("/delivery", "/city3d"):
                # Extended delivery dashboard / 3D city view.
                name = "delivery.html" if p == "/delivery" else "city3d.html"
                path = os.path.join(os.path.dirname(STATIC_INDEX), name)
                if os.path.exists(path):
                    with open(path, "rb") as f:
                        return self._send(200, f.read(), "text/html; charset=utf-8")
            return self._json({"ok": False, "error": "Not Found"}, 404)

        def do_POST(self):
            p = urlparse(self.path).path
            try:
                req = json.loads(self._body().decode("utf-8") or "{}")
            except Exception:
                req = {}
            if p == "/api/mission/start":
                return self._json(hub.mission_start(req.get("waypoints"),
                                  req.get("loop", False), req.get("temporary", False)))
            if p == "/api/mission/command":
                return self._json(hub.mission_command(req.get("action", "")))
            if p == "/api/nav/command":
                return self._json(hub.nav_command(req.get("action", "")))
            if p == "/api/teleop/control":
                return self._json(hub.teleop_control(req.get("active", False),
                                  req.get("resume_navigation", False)))
            if p == "/api/teleop/cmd_vel":
                return self._json(hub.teleop_cmd_vel(req.get("vx", 0), req.get("vy", 0), req.get("vyaw", 0)))
            if p == "/api/stack/start":
                return self._json(hub.stack_start(req.get("map", ""),
                                  req.get("navigation_mode", "replan_periodic"),
                                  req.get("planner", "neupan"), req.get("sru_policy", "main")))
            if p == "/api/stack/stop":
                return self._json(hub.stack_stop())
            if p == "/api/safety/control":
                return self._json(hub.safety_control(req))
            if p == "/api/safety/ack":
                return self._json({"ok": True})
            if p == "/api/camera/control":
                return self._json({"ok": True, "camera": {"enabled": False}})
            if p == "/api/audio/speak_tts":
                return self._json({"ok": True, "message": "播报已跳过（仿真）"})
            if p == "/api/record/start":
                return self._json({"ok": False, "message": "仿真模式不支持 ROS 录包"})
            if p == "/api/record/stop":
                return self._json({"ok": True})
            if p == "/api/order":
                return self._json(hub.order_api(req.get("action", "")))
            if p == "/api/task":
                return self._json(hub.task_api(req))
            return self._json({"ok": False, "error": "Not Found"}, 404)

    return Handler


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=18090)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--speed", type=float, default=1.0)
    args = ap.parse_args()
    hub = ConsoleHub(speed=args.speed)
    server = ThreadingHTTPServer((args.host, args.port), make_handler(hub))
    print("ONS2 Web Console (simulation backend) on http://localhost:{}".format(args.port))
    print("Official UI: http://localhost:{}  |  Delivery: /delivery  |  3D City: /city3d".format(args.port))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        hub.running = False
        server.shutdown()


if __name__ == "__main__":
    main()
