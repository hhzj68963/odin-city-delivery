"""L4 road layer: right-hand lane graph, signals, crosswalk yielding.

The robot is a normal road-going L4 delivery vehicle. Global routes are built
on a directed lane graph rather than a free-space grid, so the vehicle keeps
to the right-hand lane. Traffic lights and pedestrian conflicts are applied
as speed gates before the local Odin1 controller outputs cmd_vel.
"""
import heapq
import math


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class LanePlanner:
    """Directed lane graph with right-hand driving and intersection turns."""

    def __init__(self, citymap):
        self.m = citymap
        self.offset = getattr(citymap, "lane_offset", 0.80)
        self.s = 1.25  # stop-line/approach distance from intersection centre
        self.nodes = {}
        self.edges = {}
        self.intersections = [(rx, ry) for ry in citymap.h_roads for rx in citymap.v_roads]
        self._build()

    def _add(self, nid, x, y):
        self.nodes[nid] = (float(x), float(y))
        self.edges[nid] = []

    def _link(self, a, b):
        if a in self.nodes and b in self.nodes:
            cost = _dist(self.nodes[a], self.nodes[b])
            self.edges[a].append((b, cost))

    def _build(self):
        hr, vr = self.m.h_roads, self.m.v_roads
        mx = self.m.width * self.m.resolution - 0.4
        my = self.m.height * self.m.resolution - 0.4
        o = self.offset
        s = self.s

        # Approach and exit nodes at every signalised intersection.
        for iy, ry in enumerate(hr):
            for ix, rx in enumerate(vr):
                ids = {
                    "E_in": "E_in_%d_%d" % (iy, ix), "E_out": "E_out_%d_%d" % (iy, ix),
                    "W_in": "W_in_%d_%d" % (iy, ix), "W_out": "W_out_%d_%d" % (iy, ix),
                    "N_in": "N_in_%d_%d" % (iy, ix), "N_out": "N_out_%d_%d" % (iy, ix),
                    "S_in": "S_in_%d_%d" % (iy, ix), "S_out": "S_out_%d_%d" % (iy, ix),
                }
                pts = {
                    "E_in": (rx - s, ry - o), "E_out": (rx + s, ry - o),
                    "W_in": (rx + s, ry + o), "W_out": (rx - s, ry + o),
                    "N_in": (rx + o, ry - s), "N_out": (rx + o, ry + s),
                    "S_in": (rx - o, ry + s), "S_out": (rx - o, ry - s),
                }
                for k, nid in ids.items():
                    self._add(nid, *pts[k])
                # Straight, left and right turns (no U-turn).
                for nid, exits in (
                    (ids["E_in"], ("E_out", "N_out", "S_out")),
                    (ids["W_in"], ("W_out", "S_out", "N_out")),
                    (ids["N_in"], ("N_out", "W_out", "E_out")),
                    (ids["S_in"], ("S_out", "E_out", "W_out")),
                ):
                    for ex in exits:
                        self._link(nid, ids[ex])

        # Lane segments between adjacent intersections.
        for iy in range(len(hr)):
            for ix in range(len(vr) - 1):
                self._link("E_out_%d_%d" % (iy, ix), "E_in_%d_%d" % (iy, ix + 1))
                self._link("W_out_%d_%d" % (iy, ix + 1), "W_in_%d_%d" % (iy, ix))
        for iy in range(len(hr) - 1):
            for ix in range(len(vr)):
                self._link("N_out_%d_%d" % (iy, ix), "N_in_%d_%d" % (iy + 1, ix))
                self._link("S_out_%d_%d" % (iy + 1, ix), "S_in_%d_%d" % (iy, ix))

        # Boundary entry/exit nodes keep the graph connected at map edges.
        for iy, ry in enumerate(hr):
            self._add("E_start_%d" % iy, 0.4, ry - o)
            self._link("E_start_%d" % iy, "E_in_%d_0" % iy)
            self._add("E_end_%d" % iy, mx, ry - o)
            self._link("E_out_%d_%d" % (iy, len(vr) - 1), "E_end_%d" % iy)
            self._add("W_start_%d" % iy, mx, ry + o)
            self._link("W_start_%d" % iy, "W_in_%d_%d" % (iy, len(vr) - 1))
            self._add("W_end_%d" % iy, 0.4, ry + o)
            self._link("W_out_%d_0" % iy, "W_end_%d" % iy)
        for ix, rx in enumerate(vr):
            self._add("N_start_%d" % ix, rx + o, 0.4)
            self._link("N_start_%d" % ix, "N_in_0_%d" % ix)
            self._add("N_end_%d" % ix, rx + o, my)
            self._link("N_out_%d_%d" % (len(hr) - 1, ix), "N_end_%d" % ix)
            self._add("S_start_%d" % ix, rx - o, my)
            self._link("S_start_%d" % ix, "S_in_%d_%d" % (len(hr) - 1, ix))
            self._add("S_end_%d" % ix, rx - o, 0.4)
            self._link("S_out_0_%d" % ix, "S_end_%d" % ix)

    def _nearest(self, point, k=8):
        scored = [(_dist(point, p), nid) for nid, p in self.nodes.items()]
        scored.sort()
        return [nid for _, nid in scored[:k]]

    def _dijkstra(self, sources, targets):
        targets = set(targets)
        best = {nid: 0.0 for nid in sources}
        came = {}
        heap = [(0.0, nid) for nid in sources]
        heapq.heapify(heap)
        end = None
        while heap:
            d, nid = heapq.heappop(heap)
            if d > best.get(nid, 1e18):
                continue
            if nid in targets:
                end = nid
                break
            for nxt, cost in self.edges.get(nid, []):
                nd = d + cost
                if nd < best.get(nxt, 1e18):
                    best[nxt] = nd
                    came[nxt] = nid
                    heapq.heappush(heap, (nd, nxt))
        if end is None:
            return None, came
        chain = [end]
        while chain[-1] in came:
            chain.append(came[chain[-1]])
        chain.reverse()
        return chain, came

    @staticmethod
    def _simplify(pts, tol=0.12):
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        for p in pts[1:-1]:
            a, b = out[-1], p
            if _dist(a, b) < 0.15:
                continue
            out.append(b)
        if _dist(out[-1], pts[-1]) > 0.15:
            out.append(pts[-1])
        # Remove collinear intermediate nodes.
        changed = True
        while changed and len(out) > 2:
            changed = False
            for i in range(1, len(out) - 1):
                ax, ay = out[i - 1]
                bx, by = out[i]
                cx, cy = out[i + 1]
                cross = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
                if cross < tol:
                    out.pop(i)
                    changed = True
                    break
        return out

    def plan(self, start, goal):
        sources = self._nearest(start, 8)
        targets = self._nearest(goal, 8)
        chain, _ = self._dijkstra(sources, targets)
        if not chain:
            return []
        path = [self.nodes[n] for n in chain]
        if _dist(start, path[0]) > 0.25:
            path.insert(0, (float(start[0]), float(start[1])))
        if _dist(goal, path[-1]) > 0.25:
            path.append((float(goal[0]), float(goal[1])))
        return self._simplify(path)


class TrafficController:
    """Signal / crosswalk / speed-limit gate applied before cmd_vel."""

    def __init__(self, citymap, network):
        self.m = citymap
        self.net = network
        self.last_reason = "GO"
        self.yield_until = 0.0

    def phase_at(self, light, sim_time):
        t = (sim_time + light.get("offset", 0.0)) % light.get("cycle", 24.0)
        return "NS" if t < light.get("ns_green", 12.0) else "EW"

    def lights_state(self, sim_time):
        return [{"x": l["x"], "y": l["y"],
                 "phase": self.phase_at(l, sim_time)}
                for l in self.m.traffic_lights]

    def speed_gate(self, robot, path, cursor, sim_time, actors):
        self.last_reason = "GO"
        # Red light: stop before the stop line, not in the intersection.
        rx = robot["x"] if isinstance(robot, dict) else robot[0]
        ry = robot["y"] if isinstance(robot, dict) else robot[1]
        for p in path[cursor:]:
            d = math.hypot(p[0] - rx, p[1] - ry)
            if d > 4.0:
                break
            for light in self.m.traffic_lights:
                if abs(p[0] - light["x"]) > 1.7 or abs(p[1] - light["y"]) > 1.7:
                    continue
                dx, dy = p[0] - rx, p[1] - ry
                direction = "EW" if abs(dx) >= abs(dy) else "NS"
                if self.phase_at(light, sim_time) != direction and d < 2.8:
                    self.last_reason = "RED_LIGHT"
                    return 0.0
        # Crosswalk yielding: only yield to actors actually at an intersection
        # crosswalk and in front of the vehicle. A bounded wait avoids deadlock
        # when a pedestrian patrols parallel to the lane.
        if sim_time >= self.yield_until:
            fx, fy = math.cos(robot["yaw"]), math.sin(robot["yaw"])
            for a in actors:
                if a.kind not in ("pedestrian", "hand_cart"):
                    continue
                at_crossing = any(abs(a.x - rx) < 2.2 and abs(a.y - ry) < 2.2
                                  for rx, ry in self.net.intersections)
                if not at_crossing:
                    continue
                dx, dy = a.x - robot["x"], a.y - robot["y"]
                d = math.hypot(dx, dy)
                if d < 2.0 and (dx * fx + dy * fy) > 0:
                    self.yield_until = sim_time + 2.5
                    break
        if sim_time < self.yield_until:
            self.last_reason = "YIELD_CROSSWALK"
            return 0.0
        return 1.0
