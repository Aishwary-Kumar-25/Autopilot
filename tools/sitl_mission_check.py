#!/usr/bin/env python3
"""
End-to-end mission check with pymavlink as the ground station, speaking the
MAVLink mission protocol the way QGroundControl's Plan view does.

Starts build/autopilot_sitl, then as the GCS:
  AVAILABLE_MODES (mode names) -> upload a plan with a bad item (refused, old plan
  kept) -> upload the real plan (TAKEOFF, 2 waypoints with a hold, RTL) ->
  download it again and compare -> MISSION_SET_CURRENT -> AUTO with MISSION_START ->
  arm with no joystick at all -> watch MISSION_CURRENT / MISSION_ITEM_REACHED /
  HOME_POSITION / NAV_CONTROLLER_OUTPUT -> lands back home and disarms itself.

    pip install pymavlink
    python3 tools/sitl_mission_check.py [--sitl build/autopilot_sitl] [--port 14561] [--speedup 3]

Exit code 0 = all checks passed.
"""
import argparse
import math
import os
import subprocess
import sys
import threading
import time

os.environ["MAVLINK20"] = "1"
from pymavlink import mavutil  # noqa: E402
from pymavlink.dialects.v20 import development as mav  # noqa: E402  (common + AVAILABLE_MODES)

FAIL = []
R_EARTH = 6378137.0


def check(cond, what):
    print(("  ok   " if cond else "  FAIL ") + what)
    if not cond:
        FAIL.append(what)


def offset(lat, lon, north, east):
    return (lat + math.degrees(north / R_EARTH),
            lon + math.degrees(east / (R_EARTH * math.cos(math.radians(lat)))))


def dist_m(lat1, lon1, lat2, lon2):
    n = math.radians(lat2 - lat1) * R_EARTH
    e = math.radians(lon2 - lon1) * R_EARTH * math.cos(math.radians(lat1))
    return math.hypot(n, e)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sitl", default=os.path.join(os.path.dirname(__file__), "..", "build", "autopilot_sitl"))
    ap.add_argument("--port", type=int, default=14561)
    ap.add_argument("--speedup", type=float, default=3.0)
    args = ap.parse_args()

    gcs = mavutil.mavlink_connection("udpin:127.0.0.1:%d" % args.port, source_system=255, source_component=190,
                                     dialect="development")
    sitl = subprocess.Popen([args.sitl, "--gcs", "127.0.0.1:%d" % args.port, "--duration", "150", "--quiet",
                             "--storage", "none", "--speedup", str(args.speedup)],
                            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    stop = threading.Event()
    lock = threading.Lock()
    inbox = []
    texts = []
    state = {}

    def gcs_tx():
        while not stop.is_set():   # heartbeat only: no joystick, no RC at all
            gcs.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            time.sleep(0.2)

    def gcs_rx():
        while not stop.is_set():
            m = gcs.recv_match(blocking=True, timeout=0.2)
            if m is None:
                continue
            t = m.get_type()
            with lock:
                state[t] = m
                if t == "STATUSTEXT":
                    texts.append(m.text)
                    print("    [vehicle] " + m.text)
                inbox.append(m)

    def wait_msg(mtype, pred=lambda m: True, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            with lock:
                for i, m in enumerate(inbox):
                    if m.get_type() == mtype and pred(m):
                        del inbox[i]
                        return m
            time.sleep(0.01)
        return None

    def drain():
        with lock:
            inbox.clear()

    def command(cmd, *p, timeout=3.0):
        p = list(p) + [0] * (7 - len(p))
        drain()
        gcs.mav.command_long_send(1, 1, cmd, 0, *p)
        a = wait_msg("COMMAND_ACK", lambda m: m.command == cmd, timeout)
        return a.result if a else None

    def upload(items):
        """QGC-style upload; returns the final MISSION_ACK type (or None)."""
        drain()
        gcs.mav.mission_count_send(1, 1, len(items), mav.MAV_MISSION_TYPE_MISSION)
        while True:
            m = wait_msg("MISSION_REQUEST_INT", timeout=3.0) if True else None
            if m is None:
                a = wait_msg("MISSION_ACK", timeout=0.5)
                return a.type if a else None
            it = items[m.seq]
            gcs.mav.mission_item_int_send(1, 1, m.seq, it["frame"], it["cmd"], 0, 1, it.get("p1", 0), it.get("p2", 0),
                                          0, it.get("p4", 0), it.get("x", 0), it.get("y", 0), it.get("z", 0),
                                          mav.MAV_MISSION_TYPE_MISSION)
            if m.seq == len(items) - 1:
                a = wait_msg("MISSION_ACK", timeout=3.0)
                return a.type if a else None
            # a refused item ends the upload with a MISSION_ACK instead of the next request
            with lock:
                acks = [x for x in inbox if x.get_type() == "MISSION_ACK"]
            if acks:
                drain()
                return acks[-1].type

    def download():
        drain()
        gcs.mav.mission_request_list_send(1, 1, mav.MAV_MISSION_TYPE_MISSION)
        c = wait_msg("MISSION_COUNT")
        if c is None:
            return None
        out = []
        for i in range(c.count):
            gcs.mav.mission_request_int_send(1, 1, i, mav.MAV_MISSION_TYPE_MISSION)
            m = wait_msg("MISSION_ITEM_INT", lambda m, i=i: m.seq == i)
            if m is None:
                return None
            out.append(m)
        gcs.mav.mission_ack_send(1, 1, mav.MAV_MISSION_ACCEPTED, mav.MAV_MISSION_TYPE_MISSION)
        return out

    try:
        hb = gcs.wait_heartbeat(timeout=10)
        check(hb is not None, "vehicle heartbeat received")
        if hb is None:
            return
        threading.Thread(target=gcs_tx, daemon=True).start()
        threading.Thread(target=gcs_rx, daemon=True).start()

        print("modes")
        drain()
        r = command(mav.MAV_CMD_REQUEST_MESSAGE, 435, 0)
        check(r == mav.MAV_RESULT_ACCEPTED, "REQUEST_MESSAGE(AVAILABLE_MODES) accepted")
        names = {}
        end = time.time() + 2
        while time.time() < end and len(names) < 7:
            m = wait_msg("AVAILABLE_MODES", timeout=0.5)
            if m:
                names[m.custom_mode] = m.mode_name
        check(names.get(4) == "AUTO" and names.get(5) == "RTL" and len(names) == 7,
              "7 modes, 4 = AUTO, 5 = RTL (%s)" % names)

        print("home")
        g = wait_msg("GLOBAL_POSITION_INT", timeout=10)
        check(g is not None, "GPS position before arming")
        lat0, lon0 = g.lat * 1e-7, g.lon * 1e-7
        r = command(mav.MAV_CMD_REQUEST_MESSAGE, 242)
        h = wait_msg("HOME_POSITION", timeout=2)
        check(r == mav.MAV_RESULT_ACCEPTED and h is not None and dist_m(lat0, lon0, h.latitude * 1e-7, h.longitude * 1e-7) < 2,
              "HOME_POSITION at the vehicle")

        print("upload")
        rel = mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT

        def wp(n, e, alt, hold=0.0):
            la, lo = offset(lat0, lon0, n, e)
            return {"frame": rel, "cmd": mav.MAV_CMD_NAV_WAYPOINT, "x": int(round(la * 1e7)), "y": int(round(lo * 1e7)),
                    "z": alt, "p1": hold}
        plan = [{"frame": rel, "cmd": mav.MAV_CMD_NAV_TAKEOFF, "z": 8.0},
                wp(20, 0, 8), wp(20, 15, 10, hold=2.0),
                {"frame": mav.MAV_FRAME_MISSION, "cmd": mav.MAV_CMD_NAV_RETURN_TO_LAUNCH}]
        bad = plan[:2] + [{"frame": rel, "cmd": 31, "z": 5}]   # NAV_LOITER_TO_ALT: not supported
        a = upload(plan)
        check(a == mav.MAV_MISSION_ACCEPTED, "4-item plan accepted (ack %s)" % a)
        a = upload(bad)
        check(a == mav.MAV_MISSION_UNSUPPORTED, "plan with an unsupported command refused (ack %s)" % a)
        down = download()
        check(down is not None and len(down) == 4, "download returns the 4-item plan (old plan kept)")
        if down:
            same = all(d.command == p["cmd"] and d.x == p.get("x", 0) and d.y == p.get("y", 0) and
                       abs(d.z - p.get("z", 0)) < 1e-4 for d, p in zip(down, plan))
            check(same, "downloaded items match the uploaded ones")
        drain()
        gcs.mav.mission_request_list_send(1, 1, mav.MAV_MISSION_TYPE_FENCE)
        c = wait_msg("MISSION_COUNT", lambda m: m.mission_type == mav.MAV_MISSION_TYPE_FENCE)
        check(c is not None and c.count == 0, "fence list is empty")

        drain()
        gcs.mav.mission_set_current_send(1, 1, 1)
        mc = wait_msg("MISSION_CURRENT", lambda m: m.seq == 1)
        check(mc is not None, "MISSION_SET_CURRENT(1) answered with MISSION_CURRENT 1")
        gcs.mav.mission_set_current_send(1, 1, 0)

        print("fly")
        r = command(mav.MAV_CMD_MISSION_START, 0, 0)
        check(r == mav.MAV_RESULT_ACCEPTED, "MISSION_START -> AUTO (result %s)" % r)
        hbm = wait_msg("HEARTBEAT", lambda m: m.get_srcSystem() == 1 and m.custom_mode == 4, timeout=3)
        check(hbm is not None and (hbm.base_mode & mav.MAV_MODE_FLAG_AUTO_ENABLED), "heartbeat: custom mode 4, AUTO flag")
        r = command(mav.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        check(r == mav.MAV_RESULT_ACCEPTED, "armed in AUTO with no RC / joystick (result %s)" % r)

        reached = set()
        max_alt = 0.0
        nav_seen = False
        disarmed = False
        t_end = time.time() + 120.0 / max(args.speedup, 0.5)
        while time.time() < t_end:
            m = wait_msg("MISSION_ITEM_REACHED", timeout=0.05)
            if m:
                reached.add(m.seq)
                print("    reached item %d" % m.seq)
            with lock:
                gp = state.get("GLOBAL_POSITION_INT")
                hbs = state.get("HEARTBEAT")
                nav_seen = nav_seen or ("NAV_CONTROLLER_OUTPUT" in state)
            if gp:
                max_alt = max(max_alt, gp.relative_alt / 1000.0)
            if hbs and hbs.get_srcSystem() == 1 and not (hbs.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED) and reached:
                disarmed = True
                break
        check(reached >= {0, 1, 2, 3}, "MISSION_ITEM_REACHED for every item (%s)" % sorted(reached))
        check(14.0 < max_alt < 17.0, "climbed to RTL_ALT 15 m on the way home (max %.1f m)" % max_alt)
        check(nav_seen, "NAV_CONTROLLER_OUTPUT while navigating")
        check(disarmed, "landed and disarmed itself after RTL")
        with lock:
            gp = state.get("GLOBAL_POSITION_INT")
        if gp:
            d = dist_m(lat0, lon0, gp.lat * 1e-7, gp.lon * 1e-7)
            check(d < 3.0, "back home: %.1f m from the takeoff point" % d)
        check(any("Mission complete" in t for t in texts), "STATUSTEXT 'Mission complete'")
        mcur = state.get("MISSION_CURRENT")
        check(mcur is not None and mcur.mission_state == 5, "MISSION_CURRENT state COMPLETE")

        print("clear")
        drain()
        gcs.mav.mission_clear_all_send(1, 1, mav.MAV_MISSION_TYPE_MISSION)
        a = wait_msg("MISSION_ACK")
        down = download()
        check(a is not None and a.type == 0 and down == [], "MISSION_CLEAR_ALL empties the plan")
        r = command(mav.MAV_CMD_MISSION_START, 0, 0)
        check(r == mav.MAV_RESULT_DENIED, "MISSION_START with no mission is refused")
    finally:
        stop.set()
        sitl.terminate()
        try:
            sitl.wait(timeout=5)
        except subprocess.TimeoutExpired:
            sitl.kill()

    print("\n%s: %d failure(s)" % ("PASS" if not FAIL else "FAIL", len(FAIL)))
    sys.exit(1 if FAIL else 0)


if __name__ == "__main__":
    main()
