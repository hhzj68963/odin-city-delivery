"""Delivery world: order lifecycle + mission state machine.

Maps the food-delivery workflow onto ONS2's waypoint-mission contract:
  * An order = pickup(shop) -> dropoff(customer), expressed as waypoints.
  * /api/mission/start with waypoints drives the robot (auto mission).
  * 'Auto order' mode generates a stream of orders from the queue.
Mission status follows ONS2 states: IDLE/NAVIGATING/DWELLING/COMPLETED/etc.
"""
import math
import random
import time

from sim.nav import (AStarPlanner, LocalNavigator, MAX_LIN_VEL, ROBOT_RADIUS,
                     ODIN1_RAYS, ODIN1_FOV, ODIN1_MIN, ODIN1_MAX,
                     cast_odin1_observation, step_differential, wrap)
from sim.sru_policy import SRUPolicy
from sim.traffic import LanePlanner, TrafficController

SHOP_NAMES = {
    "shop_a": "川味小馆", "shop_b": "星巴克", "shop_c": "拉面屋",
    "shop_d": "便当铺", "shop_e": "甜品站",
}
HOME_NAMES = {
    "home_1": "1号楼", "home_2": "2号楼", "home_3": "3号楼", "home_4": "4号楼",
    "office_1": "写字楼A", "office_2": "写字楼B",
}


class Order:
    _seq = 1000

    def __init__(self, shop, customer, items):
        Order._seq += 1
        self.id = "ORD-{:04d}".format(Order._seq)
        self.shop = shop
        self.customer = customer
        self.items = items
        self.amount = round(random.uniform(18, 68), 2)
        self.created = time.time()
        self.status = "PENDING"  # PENDING/PICKING/DELIVERING/DONE
        self.picked_at = None
        self.done_at = None

    def to_dict(self):
        return {
            "id": self.id, "shop": self.shop, "shop_name": SHOP_NAMES.get(self.shop, self.shop),
            "customer": self.customer, "customer_name": HOME_NAMES.get(self.customer, self.customer),
            "items": self.items, "amount": self.amount, "status": self.status,
            "created": round(self.created, 1),
            "picked_at": round(self.picked_at, 1) if self.picked_at else None,
            "done_at": round(self.done_at, 1) if self.done_at else None,
        }


class DynamicActor:
    """A pedestrian or hand cart patrolling along a city road.

    Actors are dynamic obstacles only. They are never mapped, never broadcast
    over a second sensor channel, and are seen exclusively through the single
    forward Odin1 depth fan.
    """

    def __init__(self, kind, ax, ay, bx, by, speed, radius=0.24):
        self.kind = kind
        self.ax, self.ay = float(ax), float(ay)
        self.bx, self.by = float(bx), float(by)
        self.x, self.y = self.ax, self.ay
        self.speed = float(speed)
        self.radius = float(radius)
        self._to_b = True

    def step(self, dt):
        tx, ty = (self.bx, self.by) if self._to_b else (self.ax, self.ay)
        dx, dy = tx - self.x, ty - self.y
        d = math.hypot(dx, dy)
        if d < 0.05:
            self._to_b = not self._to_b
            return
        move = min(self.speed * dt, d)
        self.x += dx / d * move
        self.y += dy / d * move

    def to_dict(self):
        return {"kind": self.kind, "x": round(self.x, 2), "y": round(self.y, 2),
                "radius": self.radius}


class DeliveryWorld:
    def __init__(self, citymap):
        self.m = citymap
        # Clearance must cover the 0.8x0.55m body's corner sweep (~0.49m).
        self.global_planner = AStarPlanner(citymap, clearance=0.52)  # fallback only
        self.lane_planner = LanePlanner(citymap)
        self.traffic = TrafficController(citymap, self.lane_planner)
        self.local = LocalNavigator()
        # ONS2 planner switch: "neupan" (VFH-like safety layer) or "sru"
        # (SRU-Odin recurrent end-to-end policy, differential adaptation).
        self.sru = SRUPolicy(rays=ODIN1_RAYS, fov=ODIN1_FOV)
        self.planner = "neupan"
        self.sru_policy = "main"
        self.nav_mode = "replan_periodic"
        self.robot = {
            "x": 3.0, "y": 4.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0,
        }
        # Dynamic city actors are seen ONLY through the Odin1 forward fan.
        self.actors = self._create_actors()
        self.static_obstacles = getattr(citymap, "static_obstacles", [])
        self.depth, self.detections = cast_odin1_observation(
            citymap, self.robot, self.actors, self.static_obstacles)
        self.sim_time = 0.0  # simulation clock (advances by dt; independent of wall time)
        # Stuck detection / escape (ONS2 stuck-escape analogue)
        self._stuck_acc = 0.0     # accumulated time with near-zero displacement
        self._escape_until = 0.0  # sim time until which escape manoeuvre runs
        self._escape_dir = 1.0
        # Mission state (ONS2-compatible)
        self.mission_status = {
            "state": "IDLE", "target": None, "current_waypoint_idx": 0,
            "total_waypoints": 0, "progress_percent": 0.0,
            "distance_to_target_m": 0.0, "loop": False,
        }
        self.waypoints = []
        self.path = []
        self.path_idx = 0
        self.path_cursor = 0  # monotonic index into self.path; never moves back
        self._dwell_until = 0.0
        self._pause = False
        self._loop = False
        # Orders / business metrics
        self.orders = []
        self.active_order = None
        self.completed_orders = 0
        self.total_revenue = 0.0
        self.distance_travelled = 0.0
        self.collisions = 0
        self.actor_near_misses = 0
        self._actor_near_flag = False
        # User-dispatched coordinate task queue (FIFO by submission time).
        self.task_queue = []
        self.active_task = None
        self.completed_tasks = []
        self._task_seq = 0
        self.traffic_reason = "GO"
        # Auto-order generator
        self.auto_mode = True
        self._next_order_at = 3.0
        self.estop = False
        self.teleop_active = False
        self.teleop_cmd = [0.0, 0.0, 0.0]
        self.started_at = time.time()

    # ---- city actors + planner configuration -------------------------------
    def _create_actors(self):
        """Pedestrians/carts patrolling city roads; seen only by Odin1 depth."""
        return [
            DynamicActor("pedestrian", 5.5, 4.0, 11.5, 4.0, 0.55, 0.24),
            DynamicActor("pedestrian", 13.0, 4.0, 18.0, 4.0, 0.48, 0.24),
            DynamicActor("hand_cart", 19.5, 10.0, 25.0, 10.0, 0.32, 0.32),
            DynamicActor("pedestrian", 5.5, 16.0, 11.5, 16.0, 0.52, 0.24),
            DynamicActor("pedestrian", 13.0, 22.0, 19.0, 22.0, 0.50, 0.24),
            DynamicActor("hand_cart", 20.0, 22.0, 25.0, 22.0, 0.28, 0.32),
            DynamicActor("pedestrian", 12.0, 5.0, 12.0, 9.0, 0.45, 0.24),
            DynamicActor("pedestrian", 12.0, 17.0, 12.0, 21.0, 0.45, 0.24),
        ]

    def _update_actors(self, dt):
        for a in self.actors:
            a.step(dt)

    def _actor_min_gap(self):
        gaps = []
        for a in self.actors:
            gaps.append(math.hypot(a.x - self.robot["x"], a.y - self.robot["y"])
                        - a.radius - ROBOT_RADIUS)
        return min(gaps) if gaps else 99.0

    def set_planner(self, planner, sru_policy=None):
        """Map ONS2 /api/stack/start planner selection to the local controller."""
        if planner in ("neupan", "sru"):
            self.planner = planner
        if sru_policy:
            self.sru_policy = sru_policy
            self.sru.sru_policy = sru_policy
        self.sru.reset()
        return {"ok": True, "planner": self.planner, "sru_policy": self.sru_policy}

    def set_nav_mode(self, mode):
        if mode in ("replan_periodic", "escape", "neupan_only"):
            self.nav_mode = mode
        return {"ok": True, "mode": self.nav_mode}

    # ---- coordinate task queue ---------------------------------------------
    def add_task(self, x, y, kind="POINT", name=""):
        """Queue a coordinate task. Multiple tasks execute by submit time."""
        x, y = float(x), float(y)
        gx, gy = self.m.nearest_free(x, y, 0.32)
        self._task_seq += 1
        task = {
            "id": "T%04d" % self._task_seq,
            "x": round(gx, 2), "y": round(gy, 2),
            "kind": kind, "name": name or ("坐标任务 (%g, %g)" % (gx, gy)),
            "created": round(self.sim_time, 2), "status": "QUEUED",
        }
        self.task_queue.append(task)
        self.task_queue.sort(key=lambda t: t["created"])
        return task

    def task_list(self):
        return {
            "queued": [dict(t) for t in self.task_queue],
            "active": dict(self.active_task) if self.active_task else None,
        }

    def remove_task(self, task_id):
        before = len(self.task_queue)
        self.task_queue = [t for t in self.task_queue if t["id"] != task_id]
        return {"ok": len(self.task_queue) < before}

    def clear_tasks(self):
        self.task_queue = []
        return {"ok": True}

    def _dispatch_next_task(self):
        if not self.task_queue:
            return False
        task = self.task_queue.pop(0)
        task["status"] = "EXECUTING"
        self.active_task = task
        self.active_order = None
        self.start_mission([{
            "x": task["x"], "y": task["y"], "yaw": 0,
            "dwell_sec": 1.0, "name": task["name"],
        }])
        return True

    def _complete_active_task(self):
        if not self.active_task:
            return
        self.active_task["status"] = "DONE"
        self.completed_tasks.append(dict(self.active_task))
        self.active_task = None

    # ---- order generation ---------------------------------------------------
    def generate_order(self):
        shop = random.choice(self.m.shops)
        customer = random.choice(self.m.customers)
        menu = ["宫保鸡丁饭", "牛肉面", "拿铁", "照烧鸡腿饭", "芒果甜品", "三明治", "麻辣烫"]
        items = random.sample(menu, random.randint(1, 2))
        order = Order(shop, customer, " + ".join(items))
        order.created = self.sim_time
        self.orders.insert(0, order)
        if len(self.orders) > 30:
            self.orders.pop()
        return order

    def dispatch_order(self, order):
        """Convert an order into a 2-waypoint ONS2 mission: shop, then customer."""
        sx, sy = self.m.landmarks[order.shop]
        cx, cy = self.m.landmarks[order.customer]
        sx, sy = self.m.nearest_free(sx, sy, 0.35)
        cx, cy = self.m.nearest_free(cx, cy, 0.35)
        self.active_order = order
        order.status = "PICKING"
        wps = [
            {"x": sx, "y": sy, "yaw": 0, "dwell_sec": 2.0, "name": "取餐·" + SHOP_NAMES.get(order.shop, order.shop)},
            {"x": cx, "y": cy, "yaw": 0, "dwell_sec": 2.0, "name": "送达·" + HOME_NAMES.get(order.customer, order.customer)},
        ]
        self.start_mission(wps)

    # ---- mission API (matches ONS2 /api/mission/start) ----------------------
    def start_mission(self, waypoints, loop=False, temporary=False):
        if not waypoints:
            return {"ok": False, "message": "waypoints 为空"}
        self.waypoints = list(waypoints)
        self._loop = bool(loop)
        self._pause = False
        self.path_idx = 0
        self.path_cursor = 0
        self._dwell_until = 0.0
        self.sru.reset()  # new episode resets SRU recurrent memory
        self._replan()
        self.mission_status.update({
            "state": "NAVIGATING", "current_waypoint_idx": 0,
            "total_waypoints": len(self.waypoints), "loop": self._loop,
        })
        return {"ok": True, "message": "任务已下发 ({} 个航点)".format(len(self.waypoints))}

    def mission_command(self, action):
        if action == "pause":
            self._pause = True
            self.mission_status["state"] = "PAUSED"
            return {"ok": True, "message": "已暂停"}
        if action == "resume":
            self._pause = False
            if self.waypoints:
                self.mission_status["state"] = "NAVIGATING"
            return {"ok": True, "message": "已继续"}
        if action in ("skip", "cancel", "reset", "return_home"):
            if action == "return_home":
                hx, hy = self.m.nearest_free(*self.m.landmarks["depot"], radius=0.35)
                self.waypoints = [{"x": hx, "y": hy, "yaw": 0, "dwell_sec": 0, "name": "返航·充电站"}]
            else:
                self.waypoints = []
            self.path = []
            self.mission_status.update({
                "state": "CANCELLED" if action != "return_home" else "RETURNING_HOME",
                "current_waypoint_idx": 0, "total_waypoints": len(self.waypoints),
                "target": None, "progress_percent": 0.0,
            })
            if self.active_order and action == "cancel":
                self.active_order.status = "PENDING"
                self.active_order = None
            if self.active_task and action in ("cancel", "reset"):
                self.active_task["status"] = "CANCELLED"
                self.active_task = None
            return {"ok": True, "message": {"skip": "已跳过", "cancel": "已取消", "reset": "已重置", "return_home": "返航中"}[action]}
        return {"ok": False, "message": "未知任务指令: " + action}

    def _replan(self):
        if self.path_idx >= len(self.waypoints):
            return
        wp = self.waypoints[self.path_idx]
        goal = self.m.nearest_free(wp["x"], wp["y"], 0.32)
        start = (self.robot["x"], self.robot["y"])
        self.path = self.lane_planner.plan(start, goal)
        if not self.path:
            self.path = self.global_planner.plan(start, goal)
        if not self.path:
            self.path = [goal]
        self.path_cursor = 0
        self.mission_status["target"] = {"x": goal[0], "y": goal[1]}

    # ---- simulation step ----------------------------------------------------
    def step(self, dt):
        self.sim_time += dt
        now = self.sim_time
        self._update_actors(dt)
        # Auto generate orders when idle-ish.
        if self.auto_mode and now >= self._next_order_at:
            self.generate_order()
            self._next_order_at = now + random.uniform(10, 18)
        # User coordinate tasks have priority and execute one-by-one by submit time.
        if (self.mission_status["state"] in ("IDLE", "COMPLETED", "CANCELLED")
                and not self.active_order and not self.active_task):
            if not self._dispatch_next_task():
                pending = [o for o in self.orders if o.status == "PENDING"]
                if pending:
                    self.dispatch_order(pending[-1])

        # E-stop / teleop overrides.
        cmd = [0.0, 0.0, 0.0]
        if self.estop:
            self.mission_status["state"] = "PAUSED" if self.waypoints else "IDLE"
        elif self.teleop_active:
            cmd = list(self.teleop_cmd)
        elif self._pause:
            cmd = [0.0, 0.0, 0.0]
        elif now < self._escape_until:
            # Stuck escape: reverse slightly while rotating toward the open side.
            cmd = [-0.12, 0.0, self._escape_dir * 0.9]
            self.mission_status["state"] = "RECOVERING"
        else:
            cmd = self._mission_step(now, dt)

        # L4 rule layer: red lights and crosswalk yielding gate forward speed.
        if cmd[0] > 0:
            gate = self.traffic.speed_gate(self.robot, self.path, self.path_cursor,
                                           now, self.actors)
            self.traffic_reason = self.traffic.last_reason
            cmd[0] *= gate
            if gate == 0.0 and self.waypoints:
                self.mission_status["state"] = "WAITING_TRAFFIC"
        else:
            self.traffic_reason = "GO"

        # Integrate differential drive.
        before = (self.robot["x"], self.robot["y"])
        collided = step_differential(self.robot, cmd, dt, self.m)
        moved = math.hypot(self.robot["x"] - before[0], self.robot["y"] - before[1])
        self.distance_travelled += moved
        if moved > 0.003:
            self.mission_status["state"] = "NAVIGATING" if self.mission_status["state"] not in ("DWELLING",) else "DWELLING"
        if collided and moved < 1e-4:
            self.collisions += 1
            self._stuck_acc += dt
        elif moved > 0.004:
            self._stuck_acc = 0.0
        else:
            self._stuck_acc += dt
        # Trigger escape if stuck for ~1.2 s during an active mission and not near goal.
        near_goal = self.mission_status.get("distance_to_target_m", 99) < 1.0
        if (self._stuck_acc > 1.2 and now >= self._escape_until and not near_goal
                and self.waypoints and not self.estop and not self.teleop_active):
            # Choose the side with more clearance from the Odin1 forward fan.
            n = len(self.depth)
            left = sum(self.depth[:n // 2])
            right = sum(self.depth[n // 2:])
            self._escape_dir = 1.0 if right >= left else -1.0
            self._escape_until = now + 1.5
            self._stuck_acc = 0.0
            self._pause = False
        # Track near misses with dynamic actors (they are only seen via Odin1).
        gap = self._actor_min_gap()
        if gap < 0.18 and not self._actor_near_flag:
            self.actor_near_misses += 1
            self._actor_near_flag = True
        elif gap > 0.45:
            self._actor_near_flag = False
        # Re-cast Odin1 depth with semantic classification (single sensor).
        self.depth, self.detections = cast_odin1_observation(
            self.m, self.robot, self.actors, self.static_obstacles)

    def _mission_step(self, now, dt):
        if not self.waypoints:
            return [0.0, 0.0, 0.0]
        # Dwell at waypoint.
        if now < self._dwell_until:
            self.mission_status["state"] = "DWELLING"
            return [0.0, 0.0, 0.0]

        wp = self.waypoints[self.path_idx]
        if self.path_idx >= len(self.path):
            self._replan()
        goal = (wp["x"], wp["y"])
        dist = math.hypot(goal[0] - self.robot["x"], goal[1] - self.robot["y"])
        self.mission_status["distance_to_target_m"] = round(dist, 2)

        if dist <= 0.45:
            # Arrived at waypoint: begin dwell; update order.
            self._dwell_until = now + float(wp.get("dwell_sec", 0))
            self._on_waypoint_arrived(self.path_idx)
            self.path_idx += 1
            if self.path_idx >= len(self.waypoints):
                if self._loop:
                    self.path_idx = 0
                    self._replan()
                else:
                    self.mission_status["state"] = "COMPLETED"
                    self.waypoints = []
                    self.path = []
                    self._complete_active_task()
                return [0.0, 0.0, 0.0]
            self._replan()
            return [0.0, 0.0, 0.0]

        # Follow global path with local Odin1-based avoidance.
        # Advance a MONOTONIC cursor: once a path point is within 0.5 m it is
        # considered passed and never targeted again. This prevents the robot
        # from steering back toward already-traversed points.
        while self.path_cursor < len(self.path) - 1:
            p = self.path[self.path_cursor]
            if math.hypot(p[0] - self.robot["x"], p[1] - self.robot["y"]) <= 0.5:
                self.path_cursor += 1
            else:
                break
        lookahead = self.path[self.path_cursor] if self.path else goal
        # Extend to a farther point within 1.8 m for smoother pursuit.
        j = self.path_cursor
        while j + 1 < len(self.path):
            np = self.path[j + 1]
            if math.hypot(np[0] - self.robot["x"], np[1] - self.robot["y"]) <= 1.8:
                lookahead = np
                j += 1
            else:
                break
        # Progress percentage.
        done = self.path_idx / max(1, len(self.waypoints))
        seg = 1 - min(1.0, dist / max(1.0, self.mission_status.get("distance_to_target_m", 1) + dist))
        self.mission_status["progress_percent"] = round(100 * done, 1)
        if self.planner == "sru":
            return self.sru.compute(self.robot, self.depth, lookahead)
        return self.local.compute(self.robot, self.depth, lookahead)

    def _on_waypoint_arrived(self, idx):
        if not self.active_order:
            return
        order = self.active_order
        if idx == 0 and order.status == "PICKING":
            order.status = "DELIVERING"
            order.picked_at = self.sim_time
        elif idx == 1 and order.status == "DELIVERING":
            order.status = "DONE"
            order.done_at = self.sim_time
            self.completed_orders += 1
            self.total_revenue += order.amount
            self.active_order = None

    # ---- ONS2-compatible state snapshot ------------------------------------
    def snapshot(self):
        st = dict(self.mission_status)
        if self._pause:
            st["state"] = "PAUSED"

        act = None
        if self.active_order:
            act = self.active_order.to_dict()
            remaining = float(st.get("distance_to_target_m", 0.0))
            if self.active_order.status == "PICKING" and len(self.waypoints) > 1:
                sx, sy = self.m.landmarks[self.active_order.shop]
                cx, cy = self.m.landmarks[self.active_order.customer]
                remaining += math.hypot(cx - sx, cy - sy)
            act["remaining_m"] = round(remaining, 1)
            act["eta_sec"] = round(remaining / max(0.15, MAX_LIN_VEL * 0.75) + 3.0)

        gap = self._actor_min_gap()
        return {
            "pose": {
                "x": round(self.robot["x"], 3), "y": round(self.robot["y"], 3),
                "yaw": self.robot["yaw"], "yaw_deg": math.degrees(self.robot["yaw"]),
                "age_sec": 0.0,
            },
            "mission": {"status": st},
            "control": {"estop_locked": self.estop, "teleop_active": self.teleop_active},
            "navigation": {
                "planner": self.planner,
                "sru_policy": self.sru_policy,
                "mode": self.nav_mode,
                "obs_dim": self.sru.debug["obs_dim"],
                "latent_dim": self.sru.debug["latent_dim"],
                "hidden_dim": self.sru.debug["hidden_dim"],
                "traffic_reason": self.traffic_reason,
                "traffic_lights": self.traffic.lights_state(self.sim_time),
                "path": [[round(p[0], 2), round(p[1], 2)] for p in self.path],
                "path_cursor": self.path_cursor,
            },
            "sensing": {
                "sensors": {
                    "odin1_depth": True, "lidar": False, "gps": False,
                    "ring_camera": False, "external_map": False,
                },
                "rays": len(self.depth),
                "fov_deg": round(math.degrees(ODIN1_FOV), 1),
                "min_m": ODIN1_MIN,
                "max_m": ODIN1_MAX,
                "depth": [round(d, 2) for d in self.depth],
                "min_depth_m": round(min(self.depth), 2) if self.depth else ODIN1_MAX,
                "actors": [a.to_dict() for a in self.actors],
                "static_obstacles": [dict(o) for o in self.static_obstacles],
                "detections": [dict(d) for d in self.detections],
                "actor_min_gap_m": round(gap, 2),
                "actor_near_misses": self.actor_near_misses,
            },
            "business": {
                "orders": [o.to_dict() for o in self.orders],
                "active_order": act,
                "completed": self.completed_orders,
                "revenue": round(self.total_revenue, 2),
                "distance_m": round(self.distance_travelled, 1),
                "collisions": self.collisions,
                "auto_mode": self.auto_mode,
                "tasks": self.task_list(),
                "completed_tasks": self.completed_tasks[-10:],
            },
        }
