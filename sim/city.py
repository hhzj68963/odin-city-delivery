"""City map for the delivery-robot simulation.

A ROS-standard occupancy grid (0 free / 100 occupied / -1 unknown) representing
a realistic city block: a road grid, building blocks, shops and customer doors.
Pure standard library (no numpy / PIL / yaml).
"""
import math
import os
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
        for px, py, pr in [(9.0, 7.0, 1.6), (22.5, 13.0, 1.5), (15.5, 19.0, 1.6)]:
            self._carve_disc(px, py, pr)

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
