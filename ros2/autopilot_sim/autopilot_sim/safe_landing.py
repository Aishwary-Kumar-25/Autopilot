"""Vision safe landing: the companion-computer side. Plain Python, no ROS, no numpy.

On a real drone this runs on the companion computer (Raspberry Pi / Jetson) next to
the flight controller, wired to its second telemetry port. In the simulator it runs
inside the scenario runner, against autopilot_sitl --companion PORT:

    flight controller --(MAVLink: ATTITUDE, LOCAL_POSITION_NED)--> companion
    companion: downward depth camera -> height map -> flat, clear spot
    companion --(MAVLink: LANDING_TARGET, local NED)--> flight controller (LAND goes there)

Pieces, each usable on its own:
  Terrain              obstacles (boxes, cylinders) on flat ground: height and ray casting.
                       The same list the SITL physics lands on ("obstacle" bridge command).
  DepthCamera          a downward depth camera (ToF / stereo), ray-cast against Terrain from
                       the TRUE pose, with range noise. Only the simulator has this part; a
                       real camera driver replaces it.
  SafeSpotFinder       the algorithm: depth points -> 0.5 m height-map cells (height above the
                       local ground, roughness), a cell is a hazard if anything in it stands
                       more than 0.3 m above the ground or it is rough (an edge, a rock); a spot
                       is safe when every cell within `clearance` of it was seen and is not a
                       hazard. Picks the safe spot nearest to where the vehicle is, and keeps
                       it while it stays safe (no hopping between equally good spots).
  MavlinkCodec         minimal MAVLink v2 encode / decode for the messages used here.
  VisionLandingCompanion  ties it together: reads the vehicle's pose from the flight
                       controller over MAVLink, takes a depth frame at `rate_hz`, projects
                       it with that pose, and sends LANDING_TARGET while a spot exists.

The camera looks straight down the body z axis; image right = body right, image down =
body back (the same convention LANDING_TARGET's angle_x / angle_y use).
"""
import math
import random
import socket
import struct

# ---------------------------------------------------------------- terrain


class Terrain:
    """Obstacles on flat ground at height 0. Coordinates are metres north/east of the
    simulated home (the SITL's truth frame)."""

    def __init__(self, obstacles=()):
        self.boxes = []   # (n, e, half_n, half_e, h)
        self.cyls = []    # (n, e, r, h)
        for o in obstacles:
            self.add(o)

    def add(self, o):
        """o: {"box": [n, e, size_n, size_e, height]} or {"cyl": [n, e, radius, height]}."""
        if "box" in o:
            n, e, sn, se, h = [float(v) for v in o["box"]]
            self.boxes.append((n, e, sn / 2.0, se / 2.0, h))
        elif "cyl" in o or "cylinder" in o:
            n, e, r, h = [float(v) for v in o.get("cyl", o.get("cylinder"))]
            self.cyls.append((n, e, r, h))
        else:
            raise ValueError("obstacle must be {box: [n, e, size_n, size_e, h]} or {cyl: [n, e, r, h]}: %r" % (o,))

    def commands(self):
        """Bridge commands that put the same obstacles into the SITL physics."""
        out = []
        for n, e, hn, he, h in self.boxes:
            out.append("obstacle box %g %g %g %g %g" % (n, e, 2 * hn, 2 * he, h))
        for n, e, r, h in self.cyls:
            out.append("obstacle cyl %g %g %g %g" % (n, e, r, h))
        return out

    def height(self, n, e, footprint=0.0):
        """Top of the tallest obstacle within `footprint` m of (n, e); 0 = bare ground."""
        h = 0.0
        for on, oe, hn, he, oh in self.boxes:
            dn = max(0.0, abs(n - on) - hn)
            de = max(0.0, abs(e - oe) - he)
            if math.hypot(dn, de) <= footprint:
                h = max(h, oh)
        for on, oe, r, oh in self.cyls:
            if math.hypot(n - on, e - oe) - r <= footprint:
                h = max(h, oh)
        return h

    def clearance(self, n, e):
        """Horizontal distance from (n, e) to the nearest obstacle outline (0 if on/in one)."""
        best = float("inf")
        for on, oe, hn, he, _ in self.boxes:
            best = min(best, math.hypot(max(0.0, abs(n - on) - hn), max(0.0, abs(e - oe) - he)))
        for on, oe, r, _ in self.cyls:
            best = min(best, max(0.0, math.hypot(n - on, e - oe) - r))
        return best

    def raycast(self, o, d, max_range):
        """Distance along unit vector d (NED) from point o (NED, z = -height) to the first
        surface (ground or obstacle), or None beyond max_range."""
        ox, oy, oz = o
        dx, dy, dz = d
        best = max_range
        hit = False
        if dz > 1e-9:
            t = -oz / dz
            if 0.0 < t < best:
                best, hit = t, True
        for n, e, hn, he, h in self.boxes:   # slab method, box z in [-h, 0]
            t0, t1 = 0.0, best
            ok = True
            for oc, dc, lo, hi in ((ox, dx, n - hn, n + hn), (oy, dy, e - he, e + he), (oz, dz, -h, 0.0)):
                if abs(dc) < 1e-12:
                    if oc < lo or oc > hi:
                        ok = False
                        break
                    continue
                a, b = (lo - oc) / dc, (hi - oc) / dc
                if a > b:
                    a, b = b, a
                t0, t1 = max(t0, a), min(t1, b)
                if t0 > t1:
                    ok = False
                    break
            if ok and t0 > 0.0 and t0 < best:
                best, hit = t0, True
        for n, e, r, h in self.cyls:
            # top cap
            if dz > 1e-9:
                t = (-h - oz) / dz
                if 0.0 < t < best and math.hypot(ox + dx * t - n, oy + dy * t - e) <= r:
                    best, hit = t, True
            # side
            a = dx * dx + dy * dy
            if a > 1e-12:
                fx, fy = ox - n, oy - e
                b = 2 * (fx * dx + fy * dy)
                c = fx * fx + fy * fy - r * r
                disc = b * b - 4 * a * c
                if disc >= 0:
                    t = (-b - math.sqrt(disc)) / (2 * a)
                    if 0.0 < t < best and -h <= oz + dz * t <= 0.0:
                        best, hit = t, True
        return best if hit else None


# ---------------------------------------------------------------- rotations


def quat_to_rot(q):
    """Body -> NED rotation matrix from a (w, x, y, z) quaternion."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def euler_to_rot(roll, pitch, yaw):
    """Body -> NED rotation matrix, ZYX Euler angles (rad)."""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return ((cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy),
            (cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy),
            (-sp, sr * cp, cr * cp))


def rot(R, v):
    return (R[0][0] * v[0] + R[0][1] * v[1] + R[0][2] * v[2],
            R[1][0] * v[0] + R[1][1] * v[1] + R[1][2] * v[2],
            R[2][0] * v[0] + R[2][1] * v[1] + R[2][2] * v[2])


# ---------------------------------------------------------------- depth camera


class DepthCamera:
    """Downward depth camera. Ranges are measured along each pixel's ray."""

    def __init__(self, hfov_deg=75.0, vfov_deg=60.0, width=48, height=36, max_range=40.0,
                 noise_m=0.02, noise_frac=0.003, rng=None):
        self.max_range = max_range
        self.noise_m = noise_m
        self.noise_frac = noise_frac
        self.rng = rng or random.Random(1)
        tx, ty = math.tan(math.radians(hfov_deg) / 2), math.tan(math.radians(vfov_deg) / 2)
        self.rays = []   # unit vectors in the body frame
        for v in range(height):
            cy = ty * (2.0 * v / (height - 1) - 1.0)
            for u in range(width):
                cx = tx * (2.0 * u / (width - 1) - 1.0)
                bx, by, bz = -cy, cx, 1.0            # image down = body back, image right = body right
                k = 1.0 / math.sqrt(bx * bx + by * by + bz * bz)
                self.rays.append((bx * k, by * k, bz * k))

    def capture(self, terrain, pos_ned, q_body_to_ned):
        """[(ray_body, range_m)] for every pixel that hit something, from the true pose."""
        R = quat_to_rot(q_body_to_ned)
        out = []
        for r in self.rays:
            d = rot(R, r)
            t = terrain.raycast(pos_ned, d, self.max_range)
            if t is None:
                continue
            t += self.rng.gauss(0.0, self.noise_m + self.noise_frac * t)
            out.append((r, t))
        return out


# ---------------------------------------------------------------- the algorithm


class SafeSpotFinder:
    """Height map in the flight controller's local frame and the safe-spot choice."""

    def __init__(self, cell=0.5, clearance=1.25, max_height=0.3, max_rough=0.25, search_radius=12.0,
                 memory_s=10.0):
        self.cell = cell
        self.clearance = clearance
        self.max_height = max_height
        self.max_rough = max_rough
        self.search_radius = search_radius
        self.memory_s = memory_s
        self.cells = {}        # (i, j) -> (hazard: bool, t_seen)
        self.spot = None       # (n, e) chosen
        self.ground = None     # local ground height (estimator altitude frame) in the last frame
        r = int(math.ceil(clearance / cell))
        self._disk = [(di, dj) for di in range(-r, r + 1) for dj in range(-r, r + 1)
                      if math.hypot(di, dj) * cell <= clearance]

    def key(self, n, e):
        return (int(math.floor(n / self.cell)), int(math.floor(e / self.cell)))

    def centre(self, k):
        return ((k[0] + 0.5) * self.cell, (k[1] + 0.5) * self.cell)

    def add_frame(self, points, t):
        """points: [(n, e, h)] in the local frame (h up). Replaces what each seen cell held."""
        if not points:
            return
        per = {}
        for n, e, h in points:
            k = self.key(n, e)
            lo_hi = per.get(k)
            per[k] = (h, h) if lo_hi is None else (min(lo_hi[0], h), max(lo_hi[1], h))
        lows = sorted(v[0] for v in per.values())
        ground = lows[len(lows) // 4]          # most of the view is ground: 25th percentile
        self.ground = ground
        for k, (lo, hi) in per.items():
            hazard = (hi - ground) > self.max_height or (hi - lo) > self.max_rough
            self.cells[k] = (hazard, t)
        old = [k for k, (_, ts) in self.cells.items() if t - ts > self.memory_s]
        for k in old:
            del self.cells[k]

    def is_safe(self, k):
        for di, dj in self._disk:
            c = self.cells.get((k[0] + di, k[1] + dj))
            if c is None or c[0]:
                return False
        return True

    def choose(self, want_n, want_e, keep_margin=1.5):
        """The spot to land on near (want_n, want_e), or None if no safe spot was seen.
        The previous spot is kept while it stays safe and no other spot is more than
        keep_margin m closer (so it doesn't hop between equally good spots, but it
        doesn't stick to one chosen far away either)."""
        prev = None
        if self.spot is not None:
            sn, se = self.spot
            if math.hypot(sn - want_n, se - want_e) <= self.search_radius and self.is_safe(self.key(sn, se)):
                prev = (math.hypot(sn - want_n, se - want_e), self.spot)
        best = self._nearest_safe(want_n, want_e)
        if prev is not None and (best is None or prev[0] <= best[0] + keep_margin):
            return self.spot
        self.spot = best[1] if best else None
        return self.spot

    def _nearest_safe(self, want_n, want_e):
        cands = []
        for k, (hazard, _) in self.cells.items():
            if hazard:
                continue
            cn, ce = self.centre(k)
            d = math.hypot(cn - want_n, ce - want_e)
            if d <= self.search_radius:
                cands.append((d, k))
        cands.sort()
        for d, k in cands:
            if self.is_safe(k):
                return d, self.centre(k)
        return None

    def hazard_cells(self):
        return [self.centre(k) for k, (hz, _) in self.cells.items() if hz]


# ---------------------------------------------------------------- MAVLink


def _crc_accumulate(b, crc):
    tmp = b ^ (crc & 0xFF)
    tmp = (tmp ^ (tmp << 4)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def x25(data, crc=0xFFFF):
    for b in data:
        crc = _crc_accumulate(b, crc)
    return crc


class MavlinkCodec:
    """Just enough MAVLink v2 for the companion: encode HEARTBEAT and LANDING_TARGET,
    decode ATTITUDE and LOCAL_POSITION_NED (the vehicle's pose)."""
    CRC_EXTRA = {0: 50, 30: 39, 32: 185, 149: 200}

    def __init__(self, sysid=1, compid=191):
        self.sysid, self.compid, self.seq = sysid, compid, 0
        self._buf = b""

    def frame(self, msgid, payload):
        while len(payload) > 1 and payload[-1] == 0:   # v2 trailing-zero truncation
            payload = payload[:-1]
        hdr = struct.pack("<BBBBBBBHB", 0xFD, len(payload), 0, 0, self.seq & 0xFF, self.sysid, self.compid,
                          msgid & 0xFFFF, msgid >> 16)
        self.seq += 1
        crc = x25(hdr[1:] + payload)
        crc = _crc_accumulate(self.CRC_EXTRA[msgid], crc)
        return hdr + payload + struct.pack("<H", crc)

    def heartbeat(self):
        # custom_mode, type ONBOARD_CONTROLLER (18), autopilot INVALID (8), base_mode, status ACTIVE, version 3
        return self.frame(0, struct.pack("<IBBBBB", 0, 18, 8, 0, 4, 3))

    def landing_target(self, time_usec, n, e, d, frame=1, kind=3):
        """position_valid = 1, `frame` 1 = MAV_FRAME_LOCAL_NED; type 3 = VISION_OTHER."""
        p = struct.pack("<QfffffBB", int(time_usec), 0.0, 0.0, 0.0, 0.0, 0.0, 0, frame)
        p += struct.pack("<fff4fBB", n, e, d, 1.0, 0.0, 0.0, 0.0, kind, 1)
        return self.frame(149, p)

    def parse(self, data):
        """Feed bytes; yields (msgid, payload) for every valid v2 frame with a known CRC extra."""
        self._buf += data
        while True:
            i = self._buf.find(b"\xfd")
            if i < 0:
                self._buf = b""
                return
            self._buf = self._buf[i:]
            if len(self._buf) < 12:
                return
            ln, incompat = self._buf[1], self._buf[2]
            total = 12 + ln + (13 if incompat & 1 else 0)
            if len(self._buf) < total:
                return
            msgid = self._buf[7] | (self._buf[8] << 8) | (self._buf[9] << 16)
            payload = self._buf[10:10 + ln]
            extra = self.CRC_EXTRA.get(msgid)
            if extra is not None:
                crc = _crc_accumulate(extra, x25(self._buf[1:10 + ln]))
                if struct.unpack("<H", self._buf[10 + ln:12 + ln])[0] == crc:
                    yield msgid, payload + b"\x00" * (64 - len(payload))
            self._buf = self._buf[total:]


# ---------------------------------------------------------------- the companion


class VisionLandingCompanion:
    """The companion computer: MAVLink to the flight controller, depth camera, spot finder.

    Feed it the simulator's telemetry with on_telem() (it only uses the TRUE pose, to render
    the camera); everything it decides with comes from the flight controller over MAVLink.
    """

    def __init__(self, terrain, fc_port, fc_host="127.0.0.1", rate_hz=5.0, min_alt=1.5, seed=1,
                 camera=None, finder=None, sysid=1):
        self.terrain = terrain
        self.addr = (fc_host, fc_port)
        self.period = 1.0 / rate_hz
        self.min_alt = min_alt
        self.camera = camera or DepthCamera(rng=random.Random(seed))
        self.finder = finder or SafeSpotFinder()
        self.mav = MavlinkCodec(sysid=sysid)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.setblocking(False)
        self.pose = None          # (n, e, d, roll, pitch, yaw) from the flight controller
        self._att = None
        self._next_frame = 0.0
        self._next_hb = 0.0
        self.sent = 0
        self.frames = 0
        self.status = {"spot": None, "sent": 0, "frames": 0, "pose": False}

    def close(self):
        self.sock.close()

    def _send(self, data):
        try:
            self.sock.sendto(data, self.addr)
        except OSError:
            pass

    def poll(self):
        """Read the flight controller's pose stream."""
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
            except (BlockingIOError, socket.timeout):
                return
            except OSError:
                return
            for msgid, p in self.mav.parse(data):
                if msgid == 30:      # ATTITUDE
                    _, r, pi, y = struct.unpack_from("<Ifff", p)
                    self._att = (r, pi, y)
                elif msgid == 32 and self._att is not None:   # LOCAL_POSITION_NED
                    _, x, y, z = struct.unpack_from("<Ifff", p)
                    self.pose = (x, y, z) + self._att

    def on_telem(self, m):
        """One simulator telemetry sample (sim/sim_bridge.cpp). Returns the status dict."""
        t = m["t"]
        if t >= self._next_hb:
            self._next_hb = t + 1.0
            self._send(self.mav.heartbeat())   # also tells the SITL where we are
        self.poll()
        if t < self._next_frame:
            return self.status
        self._next_frame = t + self.period
        if self.pose is None or not m.get("armed"):
            return self.status
        n, e, d, roll, pitch, yaw = self.pose
        if -d < self.min_alt:
            return self.status
        # 1) depth frame from the true pose (the simulated camera)
        hits = self.camera.capture(self.terrain, m["truth"]["pos"], m["truth"]["q"])
        # 2) project with the flight controller's pose: the map lives in ITS local frame
        R = euler_to_rot(roll, pitch, yaw)
        pts = []
        for ray, rng_m in hits:
            v = rot(R, ray)
            pts.append((n + v[0] * rng_m, e + v[1] * rng_m, -(d + v[2] * rng_m)))
        self.finder.add_frame(pts, t)
        self.frames += 1
        # 3) the spot nearest to where the vehicle is
        spot = self.finder.choose(n, e)
        if spot is not None:
            ground_d = -(self.finder.ground or 0.0)
            self._send(self.mav.landing_target(t * 1e6, spot[0], spot[1], ground_d))
            self.sent += 1
        self.status = {"spot": list(spot) if spot else None, "sent": self.sent, "frames": self.frames,
                       "pose": True, "hazard_cells": len(self.finder.hazard_cells())}
        return self.status
