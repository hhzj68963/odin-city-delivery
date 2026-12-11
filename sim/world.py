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
                     cast_odin1_depth, step_differential, wrap)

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


class DeliveryWorld:
    def __init__(self, citymap):
        self.m = citymap
        # Clearance must cover the 0.8x0.55m body's corner sweep (~0.49m).
        self.planner = AStarPlanner(citymap, clearance=0.52)
        self.local = LocalNavigator()
        self.robot = {
            "x": 3.0, "y": 4.0, "yaw": 0.0, "vx": 0.0, "vy": 0.0, "wz": 0.0,
        }
        self.depth = cast_odin1_depth(citymap, self.robot)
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
        # Auto-order generator
        self.auto_mode = True
        self._next_order_at = 3.0
        self.estop = False
        self.teleop_active = False
        self.teleop_cmd = [0.0, 0.0, 0.0]
        self.started_at = time.time()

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
            return {"ok": True, "message": {"skip": "已跳过", "cancel": "已取消", "reset": "已重置", "return_home": "返航中"}[action]}
        return {"ok": False, "message": "未知任务指令: " + action}

    def _replan(self):
        if self.path_idx >= len(self.waypoints):
            return
        wp = self.waypoints[self.path_idx]
        goal = self.m.nearest_free(wp["x"], wp["y"], 0.32)
        self.path = self.planner.plan((self.robot["x"], self.robot["y"]), goal)
        if not self.path:
            self.path = [goal]
        self.path_cursor = 0
        self.mission_status["target"] = {"x": goal[0], "y": goal[1]}

    # ---- simulation step ----------------------------------------------------
    def step(self, dt):
        self.sim_time += dt
        now = self.sim_time
        # Auto generate orders when idle-ish.
        if self.auto_mode and now >= self._next_order_at:
            self.generate_order()
            self._next_order_at = now + random.uniform(10, 18)
        # If no active mission and pending orders exist, dispatch the oldest.
        if self.mission_status["state"] in ("IDLE", "COMPLETED", "CANCELLED") and not self.active_order:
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
        # Re-cast Odin1 depth (single sensor).
        self.depth = cast_odin1_depth(self.m, self.robot)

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
        return {
            "pose": {
                "x": round(self.robot["x"], 3), "y": round(self.robot["y"], 3),
                "yaw": self.robot["yaw"], "yaw_deg": math.degrees(self.robot["yaw"]),
                "age_sec": 0.0,
            },
            "mission": {"status": st},
            "control": {"estop_locked": self.estop, "teleop_active": self.teleop_active},
            "business": {
                "orders": [o.to_dict() for o in self.orders],
                "active_order": self.active_order.to_dict() if self.active_order else None,
                "completed": self.completed_orders,
                "revenue": round(self.total_revenue, 2),
                "distance_m": round(self.distance_travelled, 1),
                "collisions": self.collisions,
                "auto_mode": self.auto_mode,
            },
        }
