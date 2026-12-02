import math
import os
import random
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from autopilot_sim.safe_landing import (DepthCamera, MavlinkCodec, SafeSpotFinder, Terrain,  # noqa: E402
                                        euler_to_rot, quat_to_rot)

CAR = {"box": [15, 0, 4.5, 1.8, 1.5]}
TREE = {"cyl": [15, -4, 1.2, 6]}


def test_raycast_ground_box_cylinder():
    t = Terrain([CAR, TREE])
    down = (0.0, 0.0, 1.0)
    assert abs(t.raycast((0, 0, -10), down, 40) - 10.0) < 1e-9          # bare ground
    assert abs(t.raycast((15, 0, -10), down, 40) - 8.5) < 1e-9          # car roof at 1.5 m
    assert abs(t.raycast((15, -4, -10), down, 40) - 4.0) < 1e-9         # tree top at 6 m
    # sideways into the car's side, 1 m up, from 3 m south of it
    assert abs(t.raycast((9.75, 0, -1), (1.0, 0.0, 0.0), 40) - 3.0) < 1e-9
    assert t.raycast((0, 0, -10), (1.0, 0.0, 0.0), 40) is None           # level ray: never hits


def test_height_and_clearance():
    t = Terrain([CAR])
    assert t.height(15, 0) == 1.5 and t.height(15, 2) == 0.0
    assert t.height(15, 1.1, footprint=0.25) == 1.5      # a leg over the edge
    assert abs(t.clearance(15, 3) - 2.1) < 1e-9
    assert t.commands() == ["obstacle box 15 0 4.5 1.8 1.5"]


def test_rotations_agree():
    r, p, y = 0.1, -0.2, 2.0
    cr, sr, cp, sp, cy, sy = [f(a / 2) for a in (r, p, y) for f in (math.cos, math.sin)]
    q = (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)
    A, B = quat_to_rot(q), euler_to_rot(r, p, y)
    assert all(abs(A[i][j] - B[i][j]) < 1e-12 for i in range(3) for j in range(3))


def test_finder_avoids_car_and_tree():
    t = Terrain([CAR, TREE])
    cam = DepthCamera(rng=random.Random(3))
    f = SafeSpotFinder()
    for k in range(5):
        hits = cam.capture(t, (15, 0, -10), (1, 0, 0, 0))
        f.add_frame([(15 + r[0] * d, r[1] * d, 10 - r[2] * d) for r, d in hits], k * 0.2)
        spot = f.choose(15, 0)
    assert spot is not None
    assert t.height(*spot) == 0.0
    assert t.clearance(*spot) >= 1.0
    assert math.hypot(spot[0] - 15, spot[1]) < 4.0      # the nearest gap, not somewhere far


def test_finder_says_nothing_when_all_cluttered():
    rocks = [{"box": [n * 1.5, e * 1.5, 0.6, 0.6, 0.5]} for n in range(-8, 9) for e in range(-8, 9)]
    t = Terrain(rocks)
    cam = DepthCamera(rng=random.Random(1))
    f = SafeSpotFinder()
    hits = cam.capture(t, (0, 0, -8), (1, 0, 0, 0))
    f.add_frame([(r[0] * d, r[1] * d, 8 - r[2] * d) for r, d in hits], 0.0)
    assert f.choose(0, 0) is None


def test_mavlink_codec_roundtrip():
    c = MavlinkCodec(1, 191)
    frame = c.landing_target(123456789, 4.25, -3.5, -0.1)
    # the exact bytes pymavlink 2.4.50 produces for this message (seq 0, type 3)
    try:
        os.environ["MAVLINK20"] = "1"
        from pymavlink.dialects.v20 import common as M
    except ImportError:
        M = None
    if M is not None:
        mav = M.MAVLink(None)
        msg = mav.parse_buffer(frame)[0]
        assert msg.get_type() == "LANDING_TARGET"
        assert (msg.x, msg.y, msg.position_valid, msg.frame, msg.type) == (4.25, -3.5, 1, 1, 3)
        out = M.MAVLink(None, srcSystem=1, srcComponent=1)
        data = bytes(M.MAVLink_attitude_message(1, 0.1, 0.2, 0.3, 0, 0, 0).pack(out))
        data += bytes(M.MAVLink_local_position_ned_message(2, 1.5, 2.5, -10, 0, 0, 0).pack(out))
        got = list(MavlinkCodec().parse(data))
        assert [g[0] for g in got] == [30, 32]
    # our own decoder reads our own frame back
    got = list(MavlinkCodec().parse(c.heartbeat() + frame))
    assert [g[0] for g in got] == [0, 149]
