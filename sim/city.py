"""City map for the delivery-robot simulation.

A ROS-standard occupancy grid (0 free / 100 occupied / -1 unknown) representing
a realistic city block: a road grid, building blocks, shops and customer doors.
Pure standard library (no numpy / PIL / yaml).
"""
import math
import os
import random
import struct
import zlib

FREE = 0
OCCUPIED = 100
UNKNOWN = -1

RESOLUTION = 0.10               # metres per cell
WIDTH_M, HEIGHT_M = 32.0, 26.0
WIDTH = int(WIDTH_M / RESOLUTION)   # 320
HEIGHT = int(HEIGHT_M / RESOLUTION) # 260


class CityMap:
    def __init__(self):
        self.resolution = RESOLUTION
        self.width, self.height = WIDTH, HEIGHT
        self.origin = (0.0, 0.0)
        self.grid = bytearray([OCCUPIED]) * (WIDTH * HEIGHT)
        self.landmarks = {}
        self.roads = []
        self.buildings = []
        self.crosswalks = []
        self.traffic_lights = []
        self.static_obstacles = []
        self.lane_offset = 0.80  # right-hand lane centre offset from road centre
        self.h_roads = []
        self.v_roads = []
        self._generate()

    # ---- coordinates --------------------------------------------------------
    def world_to_cell(self, wx, wy):
        return int(round(wy / RESOLUTION)), int(round(wx / RESOLUTION))  # (r, c)

    def cell_to_world(self, r, c):
        return c * RESOLUTION, r * RESOLUTION

    def _carve_disc(self, wx, wy, radius):
        r0, c0 = self.world_to_cell(wx, wy)
        rad = int(math.ceil(radius / RESOLUTION))
        for dr in range(-rad, rad + 1):
            for dc in range(-rad, rad + 1):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < self.height and 0 <= c < self.width:
                    if (dr * RESOLUTION) ** 2 + (dc * RESOLUTION) ** 2 <= radius ** 2:
                        self.grid[r * self.width + c] = FREE

    def is_free(self, wx, wy, radius=0.0):
        """True if the point (and optionally a disc of given radius) is fully free."""
        if radius <= 0:
            r, c = self.world_to_cell(wx, wy)
            return 0 <= r < self.height and 0 <= c < self.width and self.grid[r * self.width + c] == FREE
        for dx, dy in ((0, 0), (radius, 0), (-radius, 0), (0, radius), (0, -radius),
                       (radius * 0.7, radius * 0.7), (-radius * 0.7, radius * 0.7),
                       (radius * 0.7, -radius * 0.7), (-radius * 0.7, -radius * 0.7)):
            r, c = self.world_to_cell(wx + dx, wy + dy)
            if not (0 <= r < self.height and 0 <= c < self.width) or self.grid[r * self.width + c] != FREE:
                return False
        return True

    def nearest_free(self, wx, wy, radius=0.35, max_cells=15):
        if self.is_free(wx, wy, radius):
            return wx, wy
        r0, c0 = self.world_to_cell(wx, wy)
        for rad in range(1, max_cells + 1):
            best, best_d = None, 1e18
            for dr in range(-rad, rad + 1):
                for dc in range(-rad, rad + 1):
                    if max(abs(dr), abs(dc)) != rad:
                        continue
                    r, c = r0 + dr, c0 + dc
                    if 0 <= r < self.height and 0 <= c < self.width:
                        nx, ny = self.cell_to_world(r, c)
                        if self.is_free(nx, ny, radius):
                            d = dr * dr + dc * dc
                            if d < best_d:
                                best_d, best = d, (nx, ny)
            if best:
                return best
        return wx, wy

    # ---- layout -------------------------------------------------------------
    def _generate(self):
        h_roads = [4.0, 10.0, 16.0, 22.0]
        v_roads = [5.0, 12.0, 19.0, 26.0]
        road_w = 3.2
        self.h_roads, self.v_roads = h_roads, v_roads
        # Start from solid buildings, carve roads.
        for i in range(self.width * self.height):
            self.grid[i] = OCCUPIED
        for ry in h_roads:
            for r in range(int((ry - road_w / 2) / RESOLUTION), int((ry + road_w / 2) / RESOLUTION)):
                if 0 <= r < self.height:
                    for c in range(self.width):
                        self.grid[r * self.width + c] = FREE
        for rx in v_roads:
            for c in range(int((rx - road_w / 2) / RESOLUTION), int((rx + road_w / 2) / RESOLUTION)):
                if 0 <= c < self.width:
                    for r in range(self.height):
                        self.grid[r * self.width + c] = FREE
        # Small plazas / parks.
        plazas = [(9.0, 7.0, 1.6), (22.5, 13.0, 1.5), (15.5, 19.0, 1.6)]
        for px, py, pr in plazas:
            self._carve_disc(px, py, pr)

        # Visual 3D building stock between roads (not part of the navigation grid).
        rng = random.Random(20261211)
        self.buildings = []
        for i in range(len(h_roads) - 1):
            for j in range(len(v_roads) - 1):
                x0 = v_roads[j] + road_w / 2 + 0.35
                x1 = v_roads[j + 1] - road_w / 2 - 0.35
                y0 = h_roads[i] + road_w / 2 + 0.35
                y1 = h_roads[i + 1] - road_w / 2 - 0.35
                if x1 - x0 < 2.0 or y1 - y0 < 2.0:
                    continue
                cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                if any((cx - px) ** 2 + (cy - py) ** 2 < (pr + 1.2) ** 2
                       for px, py, pr in plazas):
                    continue
                if (i + j) % 2 == 0:
                    rects = [(x0, y0, x1 - x0, y1 - y0)]
                else:
                    mid = (x0 + x1) / 2
                    rects = [(x0, y0, mid - x0 - 0.15, y1 - y0),
                             (mid + 0.15, y0, x1 - mid - 0.15, y1 - y0)]
                for bx, by, bw, bd in rects:
                    self.buildings.append({
                        "x": round(bx, 2), "y": round(by, 2),
                        "w": round(bw, 2), "d": round(bd, 2),
                        "h": round(rng.uniform(6.0, 18.0), 1),
                    })

        # Crosswalks and signalised intersections for the L4 rule layer.
        self.crosswalks = []
        for ry in h_roads:
            for rx in v_roads:
                for off in (-1.8, 1.8):
                    self.crosswalks.append({"x": round(rx + off, 2), "y": ry,
                                            "w": 0.9, "d": road_w, "axis": "NS"})
                    self.crosswalks.append({"x": rx, "y": round(ry + off, 2),
                                            "w": road_w, "d": 0.9, "axis": "EW"})
        self.traffic_lights = []
        for i, ry in enumerate(h_roads):
            for j, rx in enumerate(v_roads):
                self.traffic_lights.append({
                    "x": rx, "y": ry, "cycle": 24.0, "ns_green": 12.0,
                    "offset": (i * 3 + j * 5) % 12,
                })

        # Classified static obstacles beside lanes (not blocking right-hand lanes).
        self.static_obstacles = [
            {"kind": "traffic_cone", "x": 7.4, "y": 2.15, "radius": 0.16, "height": 0.5},
            {"kind": "barrier", "x": 17.2, "y": 11.55, "radius": 0.34, "height": 0.8},
            {"kind": "parked_scooter", "x": 23.8, "y": 17.65, "radius": 0.26, "height": 1.1},
            {"kind": "trash_bin", "x": 10.8, "y": 23.65, "radius": 0.22, "height": 0.9},
            {"kind": "traffic_cone", "x": 20.6, "y": 15.15, "radius": 0.16, "height": 0.5},
        ]

        self.landmarks = {
            "shop_a": (8.5, 4.0), "shop_b": (15.5, 10.0), "shop_c": (22.5, 10.0),
            "shop_d": (5.0, 17.0), "shop_e": (19.0, 22.0),
            "home_1": (26.0, 5.0), "home_2": (12.0, 16.0), "home_3": (26.0, 17.0),
            "home_4": (5.0, 22.0), "office_1": (19.0, 16.0), "office_2": (12.0, 22.0),
            "depot": (3.0, 4.0),
        }
        for wx, wy in self.landmarks.values():
            self._carve_disc(wx, wy, 0.45)

    @property
    def shops(self):
        return [k for k in self.landmarks if k.startswith("shop")]

    @property
    def customers(self):
        return [k for k in self.landmarks if k.startswith("home") or k.startswith("office")]

    # ---- export -------------------------------------------------------------
    def occupancy_pgm_bytes(self):
        data = bytearray()
        for r in reversed(range(self.height)):
            for c in range(self.width):
                v = self.grid[r * self.width + c]
                data.append(0 if v == OCCUPIED else (205 if v == UNKNOWN else 255))
        return "P5\n{} {}\n255\n".format(self.width, self.height).encode("ascii") + bytes(data)

    def occupancy_png(self):
        raw = bytearray()
        for r in reversed(range(self.height)):
            raw.append(0)  # PNG filter: None
            for c in range(self.width):
                v = self.grid[r * self.width + c]
                raw.append(0 if v == OCCUPIED else (205 if v == UNKNOWN else 255))

        def chunk(ctype, body):
            return (struct.pack(">I", len(body)) + ctype + body
                    + struct.pack(">I", zlib.crc32(ctype + body) & 0xFFFFFFFF))

        ihdr = struct.pack(">IIBBBBB", self.width, self.height, 8, 0, 0, 0, 0)
        return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr)
                + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b""))

    def write_map_files(self, directory, name="city_block"):
        os.makedirs(directory, exist_ok=True)
        pgm = os.path.join(directory, name + ".pgm")
        yml = os.path.join(directory, name + ".yaml")
        with open(pgm, "wb") as f:
            f.write(self.occupancy_pgm_bytes())
        with open(yml, "w", encoding="utf-8") as f:
            f.write("image: {}.pgm\nresolution: {}\norigin: [0.0, 0.0, 0.0]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n".format(name, RESOLUTION))
        return pgm, yml
