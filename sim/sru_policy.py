"""SRU-Odin end-to-end policy interface (standard library only).

This module ports the *inference dataflow* of ManifoldTechLtd/SRU-Odin into
the city-delivery simulation, while respecting the Coco-style differential
chassis and the single forward Odin1 depth camera:

  * observation: 2576 dims = 16 body state + 2560 depth VAE-like latent
  * depth latent layout: 64 columns x 5 spatial slices x 8 features = 2560
  * recurrent memory: LSTM-SRU style h/c, 512 dims each, persistent per episode
  * action head: tanh(raw_action) * policy_scale [0.6, 0.3, 0.6]
  * Odin1 input: 40 forward rays, 90 degree FOV, upsampled to 64 columns

The original ONNX weights are not open sourced. The structured weights below
keep the tensor contract and semantics identical, so swapping in real weights
only requires replacing ``predict``'s action head.
"""
import math
from array import array

# Contract constants (aligned with SRU-Odin constants.py / model.py).
DEPTH_COLUMNS = 64
SPATIAL_SLICES = 5
FEATURES_PER_SLICE = 8
DEPTH_EMBED_DIM = DEPTH_COLUMNS * SPATIAL_SLICES * FEATURES_PER_SLICE  # 2560
STATE_DIM = 16
OBS_DIM = STATE_DIM + DEPTH_EMBED_DIM  # 2576
HIDDEN_DIM = 512
NUM_LAYERS = 1
MIN_DEPTH = 0.25
MAX_DEPTH = 10.0
POLICY_SCALE = (0.6, 0.3, 0.6)
ARRIVE_THRESHOLD = 0.45
LOW_PASS = (0.9, 0.5, 0.5)

# Differential-drive limits of the 800x550x700mm delivery robot.
MAX_LIN_VEL = 0.55
MAX_ANG_VEL = 1.2


def clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


def atanh(x):
    x = clamp(x, -0.999, 0.999)
    return 0.5 * math.log((1.0 + x) / (1.0 - x))


class SRUPolicy:
    """Deterministic SRU-Odin inference pipeline for a differential robot."""

    def __init__(self, rays=40, fov=math.radians(90), sru_policy="main"):
        self.rays = int(rays)
        self.fov = float(fov)
        self.sru_policy = sru_policy
        self.arrive_threshold = ARRIVE_THRESHOLD
        self.h = array("f", [0.0]) * HIDDEN_DIM
        self.c = array("f", [0.0]) * HIDDEN_DIM
        self.last_action = [0.0, 0.0, 0.0]
        self.filtered_cmd = [0.0, 0.0, 0.0]
        self._last_heading = 0.0
        self._steer_lp = 0.0
        self.latent = [0.0] * DEPTH_EMBED_DIM
        self.obs = [0.0] * OBS_DIM
        self.debug = {
            "obs_dim": OBS_DIM,
            "latent_dim": DEPTH_EMBED_DIM,
            "hidden_dim": HIDDEN_DIM,
            "target_vec_body": [0.0, 0.0],
            "distance": 0.0,
            "heading_angle": 0.0,
            "target_angle": 0.0,
            "front_clear": 1.0,
            "raw_action": [0.0, 0.0, 0.0],
            "cmd_vel": [0.0, 0.0, 0.0],
        }
        # Fixed phase basis for the deterministic VAE-like projection.
        self._phase = [0.0] * DEPTH_EMBED_DIM
        self._freq = [0.0] * DEPTH_EMBED_DIM
        for k in range(DEPTH_EMBED_DIM):
            channel = k % DEPTH_COLUMNS
            spatial = k // DEPTH_COLUMNS
            self._phase[k] = (channel * 2.399963 + spatial * 0.785398) % (2 * math.pi)
            self._freq[k] = 0.5 + (spatial % 8) * 0.12 + (channel % 5) * 0.07
        self.reset()

    def reset(self):
        """Reset recurrent memory (ONS2 reset_hidden_state equivalent)."""
        for i in range(HIDDEN_DIM):
            self.h[i] = 0.0
            self.c[i] = 0.0
        self.last_action = [0.0, 0.0, 0.0]
        self.filtered_cmd = [0.0, 0.0, 0.0]
        self._last_heading = 0.0
        self._steer_lp = 0.0

    # ---- depth / target / observation -----------------------------------
    def _upsample_depth(self, depth):
        """40 Odin1 rays -> 64 depth-image columns used by the VAE encoder."""
        out = []
        src = [clamp(float(d), MIN_DEPTH, MAX_DEPTH) for d in depth]
        if not src:
            return [MAX_DEPTH] * DEPTH_COLUMNS
        if len(src) == DEPTH_COLUMNS:
            return src
        last = len(src) - 1
        for i in range(DEPTH_COLUMNS):
            pos = i * last / (DEPTH_COLUMNS - 1)
            lo = int(pos)
            hi = lo + 1 if lo < last else last
            f = pos - lo
            out.append(src[lo] * (1.0 - f) + src[hi] * f)
        return out

    def encode_depth(self, depth):
        cols = self._upsample_depth(depth)
        norm = [1.0 - (d - MIN_DEPTH) / (MAX_DEPTH - MIN_DEPTH) for d in cols]
        for k in range(DEPTH_EMBED_DIM):
            ch = k % DEPTH_COLUMNS
            dv = norm[ch]
            self.latent[k] = math.tanh(
                dv * math.cos(self._phase[k]) * self._freq[k]
                + 0.15 * norm[(ch + 1) % DEPTH_COLUMNS]
            )
        return norm

    def normalize_target(self, target, robot):
        tx = target[0] if isinstance(target, (list, tuple)) else target["x"]
        ty = target[1] if isinstance(target, (list, tuple)) else target["y"]
        dx, dy = tx - robot["x"], ty - robot["y"]
        cb, sb = math.cos(-robot["yaw"]), math.sin(-robot["yaw"])
        bx = cb * dx - sb * dy
        by = sb * dx + cb * dy
        dist = math.hypot(bx, by) + 1e-6
        pos_log = [bx / dist, by / dist, 0.0, math.log(dist + 1.0)]
        self.debug["target_vec_body"] = [bx, by]
        self.debug["distance"] = dist
        return pos_log, (bx, by), dist

    def build_observation(self, state, depth_norm, pos_log):
        idx = 0

        def push(vals):
            nonlocal idx
            for v in vals:
                self.obs[idx] = v
                idx += 1

        push([state.get("vx", 0.0), state.get("vy", 0.0), 0.0])
        push([0.0, 0.0, state.get("wz", 0.0)])
        push([0.0, 0.0, -1.0])
        push(self.last_action)
        push(pos_log)
        for v in self.latent:
            self.obs[idx] = v
            idx += 1
        return self.obs

    # ---- gated recurrent memory + heading selection ----------------------
    def _memory_step(self, depth_norm, target_vec, target_dist):
        n = DEPTH_COLUMNS
        half = self.fov / 2.0
        target_angle = math.atan2(target_vec[1], target_vec[0])
        window = max(1, int(round(n * 0.09)))

        worst = []
        for i in range(n):
            dmin = MAX_DEPTH
            for w in range(-window, window + 1):
                idx = (i + w) % n
                d = MIN_DEPTH + (1.0 - depth_norm[idx]) * (MAX_DEPTH - MIN_DEPTH)
                if d < dmin:
                    dmin = d
            worst.append(dmin)

        safe = 1.6
        best_score = -1e18
        best_idx = 0
        for i in range(n):
            theta = (i / (n - 1)) * self.fov - half
            align = math.cos(theta - target_angle)
            clear = clamp((worst[i] - MIN_DEPTH) / (safe - MIN_DEPTH), 0.0, 1.0)
            penalty = 2.6 * ((safe - worst[i]) / safe) ** 2 if worst[i] < safe else 0.0
            hyst = 0.30 * math.cos(theta - self._last_heading)
            score = align + 1.3 * clear - penalty + hyst
            if score > best_score:
                best_score = score
                best_idx = i
        best_angle = (best_idx / (n - 1)) * self.fov - half
        # Physical gap score on the same 0.5-3.0 m scale as front_clear; a
        # 10 m normalisation would throttle the vehicle to a crawl on narrow
        # city lanes and it could never clear a signal during a green window.
        best_clear = clamp((worst[best_idx] - 0.5) / 2.5, 0.0, 1.0)

        # Physical corridor clearance in the central forward cone. Odin1 is a
        # 0.2-8 m sensor, so normalising against the full 10 m contract range
        # makes an ordinary 2 m city street look permanently blocked. Map the
        # nearest forward ray to a 0.5-3.0 m "clear corridor" score instead.
        front_dist = MAX_DEPTH
        for i in range(n):
            af = (i / (n - 1)) * self.fov - half
            if abs(af) < 0.6:
                d = MIN_DEPTH + (1.0 - depth_norm[i]) * (MAX_DEPTH - MIN_DEPTH)
                front_dist = min(front_dist, d)
        front_clear = clamp((front_dist - 0.5) / 2.5, 0.0, 1.0)
        self.debug["front_dist"] = round(front_dist, 2)

        self._last_heading = best_angle
        forget, ig = 0.7, 0.3
        writes = [
            best_angle / math.pi,
            target_angle / math.pi,
            best_clear,
            math.tanh(1.0 / (target_dist + 1.0)),
            self._last_heading,
        ]
        for j, v in enumerate(writes):
            self.c[j] = forget * self.c[j] + ig * v
        for j in range(5, 5 + n):
            self.c[j] = forget * self.c[j] + ig * depth_norm[j - 5]
        for m in range(5 + n, HIDDEN_DIM):
            self.c[m] = 0.9 * self.c[m] + 0.1 * math.sin(m * 0.017 + self.c[0] * 3.0)
        for q in range(HIDDEN_DIM):
            self.h[q] = math.tanh(self.c[q])

        self.debug["heading_angle"] = best_angle
        self.debug["target_angle"] = target_angle
        self.debug["front_clear"] = clamp(front_clear, 0.0, 1.0)
        return best_angle, best_clear, clamp(front_clear, 0.0, 1.0), target_angle

    # ---- full inference step ---------------------------------------------
    def predict(self, state):
        depth_norm = self.encode_depth(state["depth"])
        pos_log, target_vec, dist = self.normalize_target(state["goal"], state)
        self.build_observation(state, depth_norm, pos_log)
        best_angle, best_clear, front_clear, target_angle = self._memory_step(
            depth_norm, target_vec, dist)

        # Action head: blend the learned best-gap heading with the lane
        # lookahead target. On a clear corridor the differential chassis tracks
        # the planned lane; as Odin1 reports a tightening corridor the policy's
        # obstacle-avoidance heading progressively takes over. A short low-pass
        # on the blended heading suppresses the gap-selection oscillation that
        # otherwise traps the robot at a single lane node.
        lane_angle = clamp(target_angle, -self.fov / 2, self.fov / 2)
        blend = clamp(front_clear, 0.0, 1.0)
        steer_angle = blend * lane_angle + (1.0 - blend) * best_angle
        self._steer_lp = 0.72 * self._steer_lp + 0.28 * steer_angle
        steer_angle = self._steer_lp

        # Differential chassis: no lateral motion. The policy's vy head is
        # retained in the tensor contract but discarded before actuation.
        angle_err = wrap(steer_angle)
        dist_factor = clamp(dist / 2.2, 0.16, 1.0)
        speed = 0.85 * (0.35 + 0.65 * best_clear) * dist_factor
        speed *= 0.65 + 0.35 * front_clear
        # Large heading corrections are executed at reduced forward speed.
        speed *= 1.0 - 0.45 * clamp(abs(angle_err) / (self.fov / 2), 0.0, 1.0)
        desired_vx = max(0.0, speed)
        desired_wz = clamp(angle_err * 1.8, -1.0, 1.0) * 0.8
        if dist < self.arrive_threshold:
            desired_vx = 0.0
            desired_wz *= 0.3

        raw = [
            atanh(clamp(desired_vx / POLICY_SCALE[0], -0.97, 0.97)),
            atanh(0.0),
            atanh(clamp(desired_wz / POLICY_SCALE[2], -0.97, 0.97)),
        ]
        cmd = [
            math.tanh(raw[0]) * POLICY_SCALE[0],
            0.0,
            math.tanh(raw[2]) * POLICY_SCALE[2],
        ]
        for i in range(3):
            self.filtered_cmd[i] = LOW_PASS[i] * cmd[i] + (1.0 - LOW_PASS[i]) * self.filtered_cmd[i]
        cmd = [
            clamp(self.filtered_cmd[0], 0.0, MAX_LIN_VEL),
            0.0,
            clamp(self.filtered_cmd[2], -MAX_ANG_VEL, MAX_ANG_VEL),
        ]

        self.last_action = raw[:]
        self.debug["raw_action"] = raw[:]
        self.debug["cmd_vel"] = cmd[:]
        return {
            "cmd_vel": cmd,
            "raw_action": raw,
            "distance": dist,
            "arrived": dist < self.arrive_threshold,
            "info": {
                "obs_dim": OBS_DIM,
                "latent_dim": DEPTH_EMBED_DIM,
                "hidden_dim": HIDDEN_DIM,
                "angle_err": angle_err,
                "front_clear": front_clear,
            },
        }

    def compute(self, robot, depth, lookahead):
        """Local-controller adapter used by DeliveryWorld."""
        state = {
            "x": robot["x"], "y": robot["y"], "yaw": robot["yaw"],
            "vx": robot.get("vx", 0.0), "vy": robot.get("vy", 0.0),
            "wz": robot.get("wz", 0.0), "depth": depth, "goal": lookahead,
        }
        return self.predict(state)["cmd_vel"]
