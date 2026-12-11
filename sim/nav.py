"""Navigation core for the Coco-style delivery robot.

Faithfully mirrors ONS2's architecture at a pedagogic level:
  * A* global planner on the occupancy grid (ONS2 `map_planner`)
  * Odin1 single forward depth sensor -> local reactive avoidance (VFH-like),
    standing in for NeuPAN/SRU local planner. Only ONE sensor is used.
  * Differential-drive chassis kinematics (Coco-like): commands are [vx, 0, wz],
    no lateral motion (supports_strafe = false).

All computation uses the Python standard library only.
"""
import heapq
import math

# Odin1 sensor model — a single forward-facing depth camera.
ODIN1_FOV = math.radians(90)     # 90-degree horizontal field of view
ODIN1_RAYS = 40                  # depth columns
ODIN1_MIN = 0.20                 # m
ODIN1_MAX = 8.0                  # m

# Coco-style delivery robot physical dimensions (metres): 800 x 550 x 700 mm.
ROBOT_LENGTH = 0.80             # front-to-back
ROBOT_WIDTH = 0.55              # left-to-right
ROBOT_HEIGHT = 0.70             # chassis / body height
ROBOT_HALF_L = ROBOT_LENGTH / 2 # 0.40
ROBOT_HALF_W = ROBOT_WIDTH / 2  # 0.275
# Conservative bounding-circle radius (used only for coarse checks / display).
ROBOT_RADIUS = math.hypot(ROBOT_HALF_L, ROBOT_HALF_W)  # ~0.485 m
MAX_LIN_VEL = 0.55              # m/s — small delivery robot speed
MAX_ANG_VEL = 1.2               # rad/s


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class AStarPlanner:
    """2D grid A* with 8-connectivity (ONS2 map_planner analogue)."""
    def __init__(self, citymap, clearance=0.35):
        self.m = citymap
        self.clearance = clearance  # metres of safety inflation
        self._build_inflated()

    def _build_inflated(self):
        """Precompute an inflated obstacle mask once (fast single-cell lookup)."""
        m = self.m
        self.blocked = bytearray(m.width * m.height)
        cells = int(math.ceil(self.clearance / m.resolution))
        # Mark obstacles, then dilate by `cells`.
        base = [i for i, v in enumerate(m.grid) if v != 0]
        for idx in base:
            r, c = divmod(idx, m.width)
            for dr in range(-cells, cells + 1):
                rr = r + dr
                if rr < 0 or rr >= m.height:
                    continue
                row = rr * m.width
                for dc in range(-cells, cells + 1):
                    cc = c + dc
                    if 0 <= cc < m.width:
                        self.blocked[row + cc] = 1

    def _blocked(self, r, c):
        if r < 0 or c < 0 or r >= self.m.height or c >= self.m.width:
            return True
        return self.blocked[r * self.m.width + c] == 1

    def plan(self, start_w, goal_w):
        m = self.m
        sr, sc = m.world_to_cell(*start_w)
        gr, gc = m.world_to_cell(*goal_w)
        if not (0 <= gr < m.height and 0 <= gc < m.width):
            return []
        # Goals near buildings: relax inflation by snapping to nearest free cell.
        if self._blocked(gr, gc) and m.grid[gr * m.width + gc] == 0:
            gx, gy = m.nearest_free(*goal_w, radius=self.clearance)
            gr, gc = m.world_to_cell(gx, gy)
        if self._blocked(gr, gc):
            gx, gy = m.nearest_free(*goal_w)
            gr, gc = m.world_to_cell(gx, gy)
        # Start cell may be inside inflated zone; use raw free cell for start.
        sr = clamp(sr, 0, m.height - 1); sc = clamp(sc, 0, m.width - 1)

        start = (sr, sc); goal = (gr, gc)
        open_heap = []
        g_score = {start: 0.0}
        came_from = {}
        h = lambda r, c: math.hypot(r - gr, c - gc)
        heapq.heappush(open_heap, (h(sr, sc), 0.0, sr, sc))
        closed = set()
        moves = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
                 (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        max_expand = 60000
        expanded = 0
        while open_heap and expanded < max_expand:
            _, gcur, r, c = heapq.heappop(open_heap)
            if (r, c) in closed:
                continue
            closed.add((r, c))
            expanded += 1
            if (r, c) == goal:
                break
            for dr, dc, cost in moves:
                nr, nc = r + dr, c + dc
                if not (0 <= nr < m.height and 0 <= nc < m.width):
                    continue
                if (nr, nc) in closed:
                    continue
                if self._blocked(nr, nc) and (nr, nc) != goal:
                    continue
                # Prevent diagonal corner cutting.
                if dr and dc:
                    if self._blocked(r, nc) or self._blocked(nr, c):
                        continue
                ng = gcur + cost
                if ng < g_score.get((nr, nc), 1e18):
                    g_score[(nr, nc)] = ng
                    came_from[(nr, nc)] = (r, c)
                    heapq.heappush(open_heap, (ng + h(nr, nc), ng, nr, nc))
        if goal not in came_from and goal != start:
            return []
        # Reconstruct
        cells = []
        cur = goal
        while cur != start:
            cells.append(cur)
            if cur not in came_from:
                return []
            cur = came_from[cur]
        cells.append(start)
        cells.reverse()
        world = [m.cell_to_world(r, c) for (r, c) in cells]
        # Snap every path node to a cell that is free within the full clearance,
        # so the differential-drive robot (radius 0.22 + safety) can actually pass.
        safe_world = []
        for (wx, wy) in world:
            sx, sy = m.nearest_free(wx, wy, self.clearance)
            safe_world.append((sx, sy))
        simplified = self._simplify(safe_world)
        return simplified

    def _simplify(self, pts):
        """Line-of-sight path smoothing."""
        if len(pts) <= 2:
            return pts
        out = [pts[0]]
        i = 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1 and not self._line_free(pts[i], pts[j]):
                j -= 1
            out.append(pts[j])
            i = j
        return out

    def _line_free(self, a, b):
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        steps = int(dist / (self.m.resolution * 0.5)) + 1
        for s in range(steps + 1):
            t = s / steps
            x = a[0] + (b[0] - a[0]) * t
            y = a[1] + (b[1] - a[1]) * t
            if not self.m.is_free(x, y, self.clearance):
                return False
        return True


def cast_odin1_observation(citymap, robot, actors=None, static_obstacles=None,
                           rays=ODIN1_RAYS, fov=ODIN1_FOV):
    """Cast the single forward Odin1 depth fan and classify each return.

    Returns ``(depth, detections)``. Detection types include building,
    pedestrian, hand_cart, traffic_cone, barrier, parked_scooter and trash_bin.
    No extra sensor is introduced: classification is inferred from the same
    depth return geometry plus the known semantic obstacle registry.
    """
    depth = []
    detections = {}
    rx, ry, yaw = robot["x"], robot["y"], robot["yaw"]
    actors = actors or []
    static_obstacles = static_obstacles or []
    for i in range(rays):
        theta = yaw + (i / (rays - 1) - 0.5) * fov
        dx, dy = math.cos(theta), math.sin(theta)
        best = ODIN1_MAX
        hit_type = None
        hit_id = None
        step = citymap.resolution * 0.5
        d = step
        while d < best:
            px, py = rx + dx * d, ry + dy * d
            if px < 0 or py < 0 or px >= citymap.width * citymap.resolution or py >= citymap.height * citymap.resolution:
                best = min(best, d)
                hit_type, hit_id = "map_boundary", "boundary"
                break
            r, c = citymap.world_to_cell(px, py)
            if not (0 <= r < citymap.height and 0 <= c < citymap.width):
                best = min(best, d)
                hit_type, hit_id = "map_boundary", "boundary"
                break
            if citymap.grid[r * citymap.width + c] != 0:
                best, hit_type, hit_id = d, "building", "building"
                break
            for j, a in enumerate(actors):
                if isinstance(a, dict):
                    ax, ay, ar = a["x"], a["y"], a["radius"]
                    kind = a.get("kind", "pedestrian")
                else:
                    ax, ay, ar = a.x, a.y, a.radius
                    kind = getattr(a, "kind", "pedestrian")
                if (px - ax) ** 2 + (py - ay) ** 2 <= ar * ar:
                    best, hit_type, hit_id = d, kind, "actor_%d" % j
                    break
            if hit_type:
                break
            for j, o in enumerate(static_obstacles):
                if (px - o["x"]) ** 2 + (py - o["y"]) ** 2 <= o["radius"] ** 2:
                    best = d
                    hit_type = o["kind"]
                    hit_id = "static_%d" % j
                    break
            if hit_type:
                break
            d += step
        depth.append(clamp(best, ODIN1_MIN, ODIN1_MAX))
        if hit_type:
            rec = detections.get(hit_id)
            if rec is None or best < rec["distance"]:
                detections[hit_id] = {"id": hit_id, "type": hit_type,
                                      "distance": round(best, 2), "ray": i}
    return depth, list(detections.values())


def cast_odin1_depth(citymap, robot, actors=None, static_obstacles=None,
                     rays=ODIN1_RAYS, fov=ODIN1_FOV):
    """Distance-only wrapper kept for the local controller contract."""
    depth, _ = cast_odin1_observation(citymap, robot, actors, static_obstacles,
                                      rays, fov)
    return depth


class LocalNavigator:
    """VFH-like local avoidance over Odin1 depth + global path following.

    Produces differential-drive commands [vx, 0, wz] with lateral velocity
    fixed to zero (Coco chassis cannot strafe).
    """
    def __init__(self):
        self.last_wz = 0.0

    def compute(self, robot, depth, lookahead, arrived=False):
        if arrived:
            return [0.0, 0.0, 0.0]
        x, y, yaw = robot["x"], robot["y"], robot["yaw"]
        # Pure-pursuit: steer toward the global lookahead point (ONS2 tracks
        # the A* path with NeuPAN; pure-pursuit is its light-weight analogue).
        target_angle = math.atan2(lookahead[1] - y, lookahead[0] - x)
        err = wrap(target_angle - yaw)

        # Odin1 (the ONLY sensor) modulates steering only for very close
        # obstacles in the forward fan, otherwise the A* path already avoids
        # all static buildings. This mirrors NeuPAN's local safety correction.
        n = len(depth)
        front_clear = min(depth[n // 2 - 3:n // 2 + 4]) if n >= 7 else min(depth)
        avoid = 0.0
        if front_clear < 0.85:
            # Bias away from the nearer side using the forward depth fan.
            left = min(depth[:n // 2])
            right = min(depth[n // 2:])
            avoid = clamp((right - left) * 0.35, -0.5, 0.5)
        steer = wrap(err + avoid)

        # Speed scales with forward clearance (slow near obstacles), and is
        # reduced while turning sharply — standard differential-drive control.
        safe = 1.2
        speed = MAX_LIN_VEL * (0.30 + 0.70 * clamp((front_clear - ODIN1_MIN) / (safe - ODIN1_MIN), 0, 1))
        speed *= 0.45 + 0.55 * max(0.0, math.cos(steer))
        wz = clamp(steer * 2.0, -MAX_ANG_VEL, MAX_ANG_VEL)
        self.last_wz = wz
        return [clamp(speed, 0, MAX_LIN_VEL), 0.0, wz]


def footprint_free(citymap, x, y, yaw, margin=0.02):
    """Check the rectangular 0.8 x 0.55 m body (4 corners + edges) is on free cells."""
    c, s = math.cos(yaw), math.sin(yaw)
    hl, hw = ROBOT_HALF_L + margin, ROBOT_HALF_W + margin
    # Body-frame corners: (+/-hl, +/-hw); rotate to world.
    corners = []
    for dx in (-hl, hl):
        for dy in (-hw, hw):
            corners.append((x + dx * c - dy * s, y + dx * s + dy * c))
    # Also sample edge midpoints for narrow gaps.
    corners += [(x + dx * c, y + dx * s) for dx in (-hl, hl)]
    corners += [(x - dy * s, y + dy * c) for dy in (-hw, hw)]
    return all(citymap.is_free(px, py) for px, py in corners)


def step_differential(robot, cmd, dt, citymap):
    """Integrate differential-drive kinematics with rectangular-footprint collision."""
    vx, _vy, wz = cmd
    nx = robot["x"] + vx * math.cos(robot["yaw"]) * dt
    ny = robot["y"] + vx * math.sin(robot["yaw"]) * dt
    wmax_x = citymap.width * citymap.resolution - ROBOT_HALF_L
    wmax_y = citymap.height * citymap.resolution - ROBOT_HALF_L
    nx = clamp(nx, ROBOT_HALF_L, wmax_x)
    ny = clamp(ny, ROBOT_HALF_L, wmax_y)
    nyaw = wrap(robot["yaw"] + wz * dt)
    collided = False
    if footprint_free(citymap, nx, ny, nyaw):
        robot["x"], robot["y"], robot["yaw"] = nx, ny, nyaw
    elif footprint_free(citymap, nx, ny, robot["yaw"]):
        # Translating with old yaw is fine; rotation blocked this step.
        robot["x"], robot["y"] = nx, ny
        collided = True
    elif footprint_free(citymap, robot["x"], robot["y"], nyaw):
        # Rotate in place to escape a corner.
        robot["yaw"] = nyaw
        collided = True
    else:
        collided = True
    robot["vx"], robot["vy"], robot["wz"] = vx, 0.0, wz
    return collided
