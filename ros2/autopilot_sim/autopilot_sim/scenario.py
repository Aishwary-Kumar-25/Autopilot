"""Scripted test scenarios for the autopilot SITL. Plain Python, no ROS.

A scenario is a YAML (or JSON) file:

    name: gps_loss_alt_hold
    description: GPS dies in a hover; the quad must keep flying on baro + IMU.
    vehicle: quad                    # quad | rover | boat | sub
    mode: alt_hold                   # passed to --mode
    sitl_args: [--frame, 4]          # any extra autopilot_sitl options
    duration: 40                     # simulated seconds
    vars:                            # numbers used as {name} in events; a [lo, hi] range is
      fault_t: [15, 25]              #   its midpoint in a normal run and uniform-random in
      wind_n: [-3, 3]                #   a randomized (data augmentation) run
      motor: {choice: [1, 2, 3, 4]}  # pick one (first in a normal run)
    setup: [wind {wind_n} 0 0]       # commands at t = 0
    events:
      - {t: 1, cmd: sticks 0 0 0 0.5}
      - {t: 1.5, cmd: arm}
      - {t: "{fault_t}", cmd: fault gps dropout}
    checks:
      - {check: reached_alt, min: 4, by: 10}
      - {check: alt_between, from: "{fault_t}", to: 40, min: 2, max: 12}
    known_issue: optional text - the scenario shows a firmware weakness that is not
                 fixed yet; it is reported as XFAIL (XPASS once fixed) and doesn't fail the suite
    world:                           # obstacles on the ground (the quad physics lands on them)
      obstacles:
        - {box: [15, 0, 4.5, 1.8, 1.5]}        # n e size_n size_e height (a car)
        - {cyl: [12, -4, 0.4, 6], at: 20}      # n e radius height, appears at t = 20 s
    companion: vision_landing        # run the vision safe-landing companion computer
                                     # (safe_landing.py) against autopilot_sitl --companion

Every check is evaluated on the recorded telemetry; see CHECKS below for the list.
"""
import copy
import csv
import json
import math
import os
import random
import re

_VAR = re.compile(r"\{([A-Za-z_][A-Za-z0-9_]*)\}")


# ---------------------------------------------------------------- loading
def load(path):
    with open(path) as f:
        text = f.read()
    if path.endswith(".json"):
        scn = json.loads(text)
    else:
        import yaml  # PyYAML: ships with ROS 2; otherwise pip install pyyaml
        scn = yaml.safe_load(text)
    scn.setdefault("name", os.path.splitext(os.path.basename(path))[0])
    scn.setdefault("vehicle", "quad")
    scn.setdefault("duration", 30)
    scn.setdefault("events", [])
    scn.setdefault("checks", [])
    scn.setdefault("setup", [])
    scn.setdefault("vars", {})
    scn.setdefault("sitl_args", [])
    scn.setdefault("world", {})
    scn["_path"] = path
    return scn


def resolve_vars(scn, rng=None):
    """Pick a value for every var: midpoint / first choice, or random when rng is given."""
    out = {}
    for k, v in (scn.get("vars") or {}).items():
        if isinstance(v, dict) and "choice" in v:
            out[k] = rng.choice(v["choice"]) if rng else v["choice"][0]
        elif isinstance(v, (list, tuple)) and len(v) == 2:
            lo, hi = float(v[0]), float(v[1])
            out[k] = rng.uniform(lo, hi) if rng else (lo + hi) / 2.0
        else:
            out[k] = v
    return out


def _fmt_value(v):
    if isinstance(v, float):
        return ("%.4f" % v).rstrip("0").rstrip(".")
    return str(v)


def substitute(value, var_values):
    """Replace {name} in strings; a string that is exactly '{name}' becomes the number itself."""
    if isinstance(value, str):
        m = _VAR.fullmatch(value.strip())
        if m and m.group(1) in var_values:
            return var_values[m.group(1)]

        def rep(mm):
            name = mm.group(1)
            if name not in var_values:
                raise KeyError("scenario uses {%s} but has no such var" % name)
            return _fmt_value(var_values[name])
        return _VAR.sub(rep, value)
    if isinstance(value, list):
        return [substitute(v, var_values) for v in value]
    if isinstance(value, dict):
        return {k: substitute(v, var_values) for k, v in value.items()}
    return value


def _evaluate_expr(v):
    """Allow simple arithmetic like '{fault_t} + 5' after substitution."""
    if isinstance(v, str) and re.fullmatch(r"[0-9eE.+\-*/() ]+", v):
        return float(eval(v, {"__builtins__": {}}, {}))  # digits and operators only
    return v


def instantiate(scn, var_values):
    """Scenario with every {var} filled in."""
    s = copy.deepcopy(scn)
    for key in ("setup", "events", "checks", "sitl_args", "duration"):
        s[key] = substitute(s[key], var_values)
    for e in s["events"]:
        e["t"] = float(_evaluate_expr(e["t"]))
    for c in s["checks"]:
        for k, v in list(c.items()):
            c[k] = _evaluate_expr(v)
    s["duration"] = float(_evaluate_expr(s["duration"]))
    obstacles = []
    for o in (s.get("world") or {}).get("obstacles", []) or []:
        o = substitute(dict(o), var_values)
        for k in ("box", "cyl", "cylinder"):
            if k in o:
                o[k] = [float(_evaluate_expr(v)) for v in o[k]]
        if "at" in o:
            o["at"] = float(_evaluate_expr(o["at"]))
        obstacles.append(o)
    s["world"] = {"obstacles": obstacles}
    s["vars_resolved"] = var_values
    return s


# ---------------------------------------------------------------- telemetry helpers
def alt(m):
    return -m["truth"]["pos"][2]


def tilt_err_deg(m):
    e = m["est"]["rpy"]
    t = m["truth"]["rpy"]
    return max(abs(e[0] - t[0]), abs(e[1] - t[1]))


def yaw_err_deg(m):
    d = (m["est"]["rpy"][2] - m["truth"]["rpy"][2] + 180.0) % 360.0 - 180.0
    return abs(d)


def tilt_deg(m):
    r, p = math.radians(m["truth"]["rpy"][0]), math.radians(m["truth"]["rpy"][1])
    return math.degrees(math.acos(max(-1.0, min(1.0, math.cos(r) * math.cos(p)))))


def hspeed(m):
    v = m["truth"]["vel"]
    return math.hypot(v[0], v[1])


def _window(tel, c, default_to=None):
    t0 = float(c.get("from", 0.0))
    t1 = float(c.get("to", default_to if default_to is not None else 1e9))
    return [m for m in tel if t0 <= m["t"] <= t1]


# ---------------------------------------------------------------- checks
def _c_reached_alt(tel, c):
    by = float(c.get("by", 1e9))
    best = max((alt(m) for m in tel if m["t"] <= by), default=float("nan"))
    return best >= float(c["min"]), "max altitude %.2f m by t=%g (need >= %g)" % (best, by, c["min"])


def _c_alt_between(tel, c):
    w = _window(tel, c)
    if not w:
        return False, "no data in window"
    lo, hi = min(alt(m) for m in w), max(alt(m) for m in w)
    ok = lo >= float(c.get("min", -1e9)) and hi <= float(c.get("max", 1e9))
    return ok, "altitude %.2f..%.2f m (allowed %s..%s)" % (lo, hi, c.get("min", "-"), c.get("max", "-"))


def _c_tilt_error_below(tel, c):
    w = [m for m in _window(tel, c) if m["armed"]]
    worst = max((tilt_err_deg(m) for m in w), default=0.0)
    return worst <= float(c["deg"]), "worst roll/pitch estimate error %.2f deg (limit %g)" % (worst, c["deg"])


def _c_yaw_error_below(tel, c):
    w = [m for m in _window(tel, c) if m["armed"]]
    worst = max((yaw_err_deg(m) for m in w), default=0.0)
    return worst <= float(c["deg"]), "worst heading estimate error %.2f deg (limit %g)" % (worst, c["deg"])


def _c_alt_error_below(tel, c):
    w = [m for m in _window(tel, c) if m["armed"]]
    worst = max((abs(m["est"]["alt"] - alt(m)) for m in w), default=0.0)
    return worst <= float(c["m"]), "worst altitude estimate error %.2f m (limit %g)" % (worst, c["m"])


def _c_max_tilt_below(tel, c):
    w = _window(tel, c)
    worst = max((tilt_deg(m) for m in w), default=0.0)
    return worst <= float(c["deg"]), "max true tilt %.1f deg (limit %g)" % (worst, c["deg"])


def _c_failsafe(tel, c):
    want = str(c.get("action", "NONE")).upper()
    w = _window(tel, c, default_to=c.get("by"))
    seen = sorted({m.get("failsafe", {}).get("action", "NONE") for m in w})
    if want == "NONE":
        ok = seen in ([], ["NONE"])
        return ok, "failsafe actions seen: %s" % ",".join(seen or ["NONE"])
    hits = [m for m in w if m.get("failsafe", {}).get("action") == want]
    if c.get("reason"):
        hits = [m for m in hits if c["reason"] in m["failsafe"].get("reasons", "")]
    first = hits[0]["t"] if hits else None
    return bool(hits), ("%s from t=%.2f (%s)" % (want, first, hits[0]["failsafe"]["reasons"]) if hits
                        else "never saw %s (seen: %s)" % (want, ",".join(seen)))


def _c_armed(tel, c):
    at = float(c["at"])
    m = min(tel, key=lambda x: abs(x["t"] - at)) if tel else None
    want = bool(c.get("value", True))
    return (m is not None and m["armed"] == want), "armed=%s at t=%.2f (want %s)" % (
        m and m["armed"], m["t"] if m else -1, want)


def _c_disarmed_by(tel, c):
    by = float(c["by"])
    after_arm = False
    for m in tel:
        if m["armed"]:
            after_arm = True
        elif after_arm and m["t"] <= by:
            return True, "disarmed at t=%.2f" % m["t"]
    return False, "still armed at t=%g" % by


def _c_motor_failed(tel, c):
    by = float(c.get("by", 1e9))
    want = int(c.get("motor", 0))
    for m in tel:
        if m["t"] > by:
            break
        if m.get("motor_failed", 0) and (want == 0 or m["motor_failed"] == want):
            return True, "FC declared motor %d failed at t=%.2f" % (m["motor_failed"], m["t"])
    return False, "FC did not declare motor %s failed by t=%g" % (want or "any", by)


def _c_active_sensor(tel, c):
    by = float(c.get("by", 1e9))
    kind, name = c["sensor"], c["name"]
    for m in tel:
        if m["t"] > by:
            break
        if m["active"].get(kind) == name and m["t"] >= float(c.get("from", 0.0)):
            return True, "active %s = %s at t=%.2f" % (kind, name, m["t"])
    last = tel[-1]["active"].get(kind) if tel else "?"
    return False, "active %s never became %s (last %s)" % (kind, name, last)


def _c_moved(tel, c):
    w = _window(tel, c)
    if len(w) < 2:
        return False, "no data in window"
    a, b = w[0]["truth"]["pos"], w[-1]["truth"]["pos"]
    d = math.hypot(b[0] - a[0], b[1] - a[1])
    ok = d >= float(c.get("min_m", 0.0)) and d <= float(c.get("max_m", 1e9))
    return ok, "moved %.2f m (allowed %s..%s)" % (d, c.get("min_m", "-"), c.get("max_m", "-"))


def _c_touchdown_speed_below(tel, c):
    worst = 0.0
    for m in _window(tel, c):
        if alt(m) < 0.5:
            worst = max(worst, m["truth"]["vel"][2])
    return worst <= float(c["mps"]), "fastest descent near the ground %.2f m/s (limit %g)" % (worst, c["mps"])


def _c_depth_between(tel, c):
    w = _window(tel, c)
    if not w:
        return False, "no data in window"
    d = [m["truth"]["pos"][2] for m in w]
    ok = min(d) >= float(c.get("min", -1e9)) and max(d) <= float(c.get("max", 1e9))
    return ok, "depth %.2f..%.2f m (allowed %s..%s)" % (min(d), max(d), c.get("min", "-"), c.get("max", "-"))


def _c_heading_change(tel, c):
    w = _window(tel, c)
    if len(w) < 2:
        return False, "no data in window"
    d = 0.0   # unwrapped: sum of the per-sample changes, so a 270 deg turn is 270, not -90
    for a, b in zip(w, w[1:]):
        d += (b["truth"]["rpy"][2] - a["truth"]["rpy"][2] + 180.0) % 360.0 - 180.0
    if c.get("direction") == "right" and d < 0 or c.get("direction") == "left" and d > 0:
        return False, "turned %.1f deg, the wrong way (wanted %s)" % (d, c["direction"])
    ok = abs(d) >= float(c.get("min_deg", 0)) and abs(d) <= float(c.get("max_deg", 1e9))
    return ok, "heading changed %.1f deg (allowed %s..%s)" % (d, c.get("min_deg", "-"), c.get("max_deg", "-"))


def _c_speed_between(tel, c):
    w = _window(tel, c)
    if not w:
        return False, "no data in window"
    s = [hspeed(m) for m in w]
    ok = min(s) >= float(c.get("min", -1)) and max(s) <= float(c.get("max", 1e9))
    return ok, "ground speed %.2f..%.2f m/s (allowed %s..%s)" % (min(s), max(s), c.get("min", "-"), c.get("max", "-"))


def _c_est(tel, c):
    """A firmware estimator field (est.<key>) within min..max: every sample in the window,
    or with any: true at least one (an event, e.g. GPS glitch detected by t)."""
    key = c["key"]
    w = _window(tel, c, default_to=c.get("by"))
    lo, hi = float(c.get("min", -1e18)), float(c.get("max", 1e18))
    vals = [(m["t"], float(m["est"].get(key, float("nan")))) for m in w]
    if not vals:
        return False, "no data in window"
    ok_t = [t for t, v in vals if lo <= v <= hi]
    rng = "%s..%s" % (c.get("min", "-"), c.get("max", "-"))
    if c.get("any"):
        return bool(ok_t), ("est.%s in %s from t=%.2f" % (key, rng, ok_t[0]) if ok_t
                            else "est.%s never in %s (last %g)" % (key, rng, vals[-1][1]))
    bad = [(t, v) for t, v in vals if not (lo <= v <= hi)]
    return not bad, ("est.%s stayed in %s" % (key, rng) if not bad
                     else "est.%s = %g at t=%.2f (allowed %s)" % (key, bad[0][1], bad[0][0], rng))


def _path_value(m, path):
    v = m
    for part in str(path).split("."):
        v = v[int(part)] if isinstance(v, list) else v[part]
    return float(v)


def _c_value(tel, c):
    """Any telemetry field by dotted path (e.g. filters.pwm_jitter, filters.notch_hz.1,
    battery.pct) within min..max: every sample in the window, at one time (at), with
    any: true at least once, with mean: the window average. armed_only: only samples
    while armed."""
    path = c["key"]
    if "at" in c:
        at = float(c["at"])
        w = [min(tel, key=lambda x: abs(x["t"] - at))] if tel else []
    else:
        w = _window(tel, c, default_to=c.get("by"))
    if c.get("armed_only"):
        w = [m for m in w if m.get("armed")]
    lo, hi = float(c.get("min", -1e18)), float(c.get("max", 1e18))
    vals = [(m["t"], _path_value(m, path)) for m in w]
    if not vals:
        return False, "no data in window"
    rng = "%s..%s" % (c.get("min", "-"), c.get("max", "-"))
    ok_t = [t for t, v in vals if lo <= v <= hi]
    if c.get("any"):
        return bool(ok_t), ("%s in %s from t=%.2f" % (path, rng, ok_t[0]) if ok_t
                            else "%s never in %s (last %g)" % (path, rng, vals[-1][1]))
    if c.get("mean"):
        avg = sum(v for _, v in vals) / len(vals)
        return lo <= avg <= hi, "mean %s = %.3g over t=%g..%g (allowed %s)" % (path, avg, vals[0][0], vals[-1][0], rng)
    bad = [(t, v) for t, v in vals if not (lo <= v <= hi)]
    if not bad:
        lo_v, hi_v = min(v for _, v in vals), max(v for _, v in vals)
        return True, "%s stayed in %s (%g..%g)" % (path, rng, lo_v, hi_v)
    return False, "%s = %g at t=%.2f (allowed %s)" % (path, bad[0][1], bad[0][0], rng)


def _c_no_failsafe_reason(tel, c):
    """The failsafe never cites this reason in the window (e.g. the reactive low-voltage
    "battery" when the predictive one should have acted first)."""
    want = c["reason"]
    w = _window(tel, c)
    reasons = [r for m in w for r in m.get("failsafe", {}).get("reasons", "").split("+") if r]
    hits = [m for m in w if want in m.get("failsafe", {}).get("reasons", "").split("+")]
    return not hits, ("failsafe %s at t=%.2f" % (want, hits[0]["t"]) if hits
                      else "never %s (seen: %s)" % (want, ",".join(sorted(set(reasons))) or "none"))


def _c_tune(tel, c):
    """An adaptive-tuning field (tune.<key>: state, roll, pitch, yaw, climb, b_roll, osc, ...)
    within min..max: every sample in the window, or with any: at least once."""
    key = c["key"]
    w = _window(tel, c, default_to=c.get("by"))
    lo, hi = float(c.get("min", -1e18)), float(c.get("max", 1e18))
    vals = [(m["t"], float((m.get("tune") or {}).get(key, float("nan")))) for m in w]
    if not vals:
        return False, "no data in window"
    ok_t = [t for t, v in vals if lo <= v <= hi]
    rng = "%s..%s" % (c.get("min", "-"), c.get("max", "-"))
    if c.get("any"):
        return bool(ok_t), ("tune.%s in %s from t=%.2f" % (key, rng, ok_t[0]) if ok_t
                            else "tune.%s never in %s (last %g)" % (key, rng, vals[-1][1]))
    bad = [(t, v) for t, v in vals if not (lo <= v <= hi)]
    return not bad, ("tune.%s stayed in %s (last %.3g)" % (key, rng, vals[-1][1]) if not bad
                     else "tune.%s = %g at t=%.2f (allowed %s)" % (key, bad[0][1], bad[0][0], rng))


def _c_max_rate_below(tel, c):
    """True body rate (roll / pitch, deg/s) stays below deg_s over the window: no oscillation."""
    lim = float(c["deg_s"])
    w = _window(tel, c)
    if not w:
        return False, "no data in window"
    worst = max(w, key=lambda m: max(abs(m["truth"]["omega"][0]), abs(m["truth"]["omega"][1])))
    v = math.degrees(max(abs(worst["truth"]["omega"][0]), abs(worst["truth"]["omega"][1])))
    return v < lim, "max roll/pitch rate %.1f deg/s at t=%.2f (limit %g)" % (v, worst["t"], lim)


def _c_near(tel, c):
    """Horizontal distance (truth) from point n,e stays within m over the window,
    or with at: the sample nearest that time."""
    n, e = float(c.get("n", 0.0)), float(c.get("e", 0.0))
    if "at" in c:
        at = float(c["at"])
        w = [min(tel, key=lambda x: abs(x["t"] - at))] if tel else []
    else:
        w = _window(tel, c)
    if not w:
        return False, "no data in window"
    d = [(m["t"], math.hypot(m["truth"]["pos"][0] - n, m["truth"]["pos"][1] - e)) for m in w]
    t, worst = max(d, key=lambda x: x[1])
    return worst <= float(c["m"]), "farthest %.2f m from (%g, %g) at t=%.2f (limit %g)" % (worst, n, e, t, c["m"])


def _mission(m):
    return m.get("mission", {})


def _c_mission_state(tel, c):
    """The mission reports state (NOT_STARTED, ACTIVE, PAUSED, COMPLETE) at some point by t."""
    want = str(c["state"]).upper()
    by = float(c.get("by", 1e9))
    for m in tel:
        if m["t"] > by:
            break
        if m["t"] >= float(c.get("from", 0.0)) and _mission(m).get("state") == want:
            return True, "mission %s at t=%.2f" % (want, m["t"])
    last = _mission(tel[-1]).get("state", "?") if tel else "?"
    return False, "mission never %s by t=%g (last %s)" % (want, by, last)


def _c_mission_seq(tel, c):
    """The mission's current item reached at least min by t (item order is 0-based)."""
    by = float(c.get("by", 1e9))
    best = max((int(_mission(m).get("seq", 0)) for m in tel if m["t"] <= by), default=-1)
    return best >= int(c["min"]), "highest current item %d by t=%g (need >= %s)" % (best, by, c["min"])


def _c_mode(tel, c):
    """The flight mode (name, e.g. RTL) is active at some point in the window."""
    want = str(c["name"]).upper()
    w = _window(tel, c, default_to=c.get("by"))
    hits = [m for m in w if str(m.get("mode_name", "")).upper() == want]
    seen = sorted({str(m.get("mode_name", "")) for m in w})
    return bool(hits), ("mode %s from t=%.2f" % (want, hits[0]["t"]) if hits
                        else "never in mode %s (seen: %s)" % (want, ",".join(seen)))


def _compass(m, name):
    for c in m.get("compass", []):
        if c.get("name") == name:
            return c
    return None


def _c_compass(tel, c):
    """A per-compass value (telemetry compass[name].<key>, e.g. cal_err, relearns, incons)
    within min..max over the window, or with at: the sample nearest that time."""
    name, key = c["name"], c["key"]
    lo, hi = float(c.get("min", -1e18)), float(c.get("max", 1e18))
    if "at" in c:
        at = float(c["at"])
        w = [min(tel, key=lambda x: abs(x["t"] - at))] if tel else []
    else:
        w = _window(tel, c, default_to=c.get("by"))
    vals = [(m["t"], _compass(m, name)) for m in w]
    vals = [(t, float(d[key])) for t, d in vals if d is not None and key in d]
    if not vals:
        return False, "no %s.%s in window" % (name, key)
    rng = "%s..%s" % (c.get("min", "-"), c.get("max", "-"))
    bad = [(t, v) for t, v in vals if not (lo <= v <= hi)]
    return not bad, ("%s.%s stayed in %s (last %.4g)" % (name, key, rng, vals[-1][1]) if not bad
                     else "%s.%s = %.4g at t=%.2f (allowed %s)" % (name, key, bad[0][1], bad[0][0], rng))

def terrain_of(scn, upto_t=None):
    """The scenario's obstacles (all of them, or those present at upto_t) as a safe_landing.Terrain."""
    from .safe_landing import Terrain
    obs = [o for o in (scn.get("world") or {}).get("obstacles", [])
           if upto_t is None or float(o.get("at", 0.0)) <= upto_t]
    return Terrain([{k: v for k, v in o.items() if k != "at"} for o in obs])


def _touchdown(tel):
    """The sample where the vehicle ended up: the first disarmed one after flying, else the last."""
    flew = False
    for m in tel:
        if m["armed"]:
            flew = True
        elif flew:
            return m
    return tel[-1] if tel else None


def _c_landed_clear(tel, c, scn=None):
    """Touched down on bare ground at least `clearance` m (horizontal) from every obstacle.
    expect: false asserts the opposite (it landed on / next to one: shows the hazard)."""
    m = _touchdown(tel)
    if m is None:
        return False, "no data"
    n, e = m["truth"]["pos"][0], m["truth"]["pos"][1]
    terrain = terrain_of(scn or {})
    gap = terrain.clearance(n, e) - 0.25   # minus the landing-gear radius (sim/quad_sim.hpp LEG_RADIUS)
    on = float(m.get("ground_h", 0.0))
    clear = on == 0.0 and gap >= float(c.get("clearance", 0.5))
    want = bool(c.get("expect", True))
    where = "on a %.1f m obstacle" % on if on > 0 else "on the ground, %.2f m from the nearest obstacle" % gap
    return clear == want, "touched down at (%.1f, %.1f) %s (t=%.1f)" % (n, e, where, m["t"])


def _c_vision_landing(tel, c):
    """The landing was steered to the companion's spot by t (shift: min distance from the plan)."""
    by = float(c.get("by", 1e9))
    hits = [m for m in tel if m["t"] <= by and m.get("vland", {}).get("active")]
    if not hits:
        rx = max((m.get("vland", {}).get("rx", 0) for m in tel), default=0)
        return False, "never landed on a companion spot (%d LANDING_TARGETs received)" % rx
    shift = max(m["vland"]["shift"] for m in hits)
    ok = shift >= float(c.get("min_shift", 0.0)) and shift <= float(c.get("max_shift", 1e9))
    return ok, "vision spot used from t=%.1f, %.1f m from the planned point" % (hits[0]["t"], shift)


def _c_no_collisions(tel, c):
    n = max((int(m.get("collisions", 0)) for m in tel), default=0)
    return n == 0, "%d collision(s) with an obstacle's side" % n


CHECKS = {
    "reached_alt": _c_reached_alt,               # min, by
    "alt_between": _c_alt_between,               # from, to, min, max   (true altitude, m)
    "depth_between": _c_depth_between,           # from, to, min, max   (true depth, m, down +)
    "tilt_error_below": _c_tilt_error_below,     # deg, from, to        (estimate vs truth, roll/pitch)
    "yaw_error_below": _c_yaw_error_below,       # deg, from, to
    "alt_error_below": _c_alt_error_below,       # m, from, to
    "max_tilt_below": _c_max_tilt_below,         # deg, from, to        (true tilt: did it flip?)
    "failsafe": _c_failsafe,                     # action NONE|LAND|TERMINATE, [reason], from, to/by
    "armed": _c_armed,                           # at, value
    "disarmed_by": _c_disarmed_by,               # by
    "motor_failed": _c_motor_failed,             # motor (1-based, 0 = any), by
    "active_sensor": _c_active_sensor,           # sensor imu|baro|mag|gps, name, [from], by
    "moved": _c_moved,                           # min_m, max_m, from, to (horizontal, truth)
    "speed_between": _c_speed_between,           # min, max, from, to
    "heading_change": _c_heading_change,         # min_deg, max_deg, [direction right|left], from, to
    "touchdown_speed_below": _c_touchdown_speed_below,  # mps
    "est": _c_est,                               # key (est.<key>), min, max, from, to/by, [any]
    "value": _c_value,                           # key (dotted telemetry path), min, max, from, to/by | at, [any|mean], [armed_only]
    "no_failsafe_reason": _c_no_failsafe_reason, # reason (e.g. battery), from, to
    "near": _c_near,                             # n, e, m, from, to | at  (horizontal, truth, m)
    "tune": _c_tune,                             # key (tune.<key>), min, max, from, to/by, [any]
    "max_rate_below": _c_max_rate_below,         # deg_s, from, to   (true roll/pitch rate)
    "mission_state": _c_mission_state,           # state NOT_STARTED|ACTIVE|PAUSED|COMPLETE, [from], by
    "mission_seq": _c_mission_seq,               # min (0-based item), by
    "mode": _c_mode,                             # name (e.g. RTL, LAND), from, to/by
    "compass": _c_compass,                       # name (SIM_MAG|SIM_MAG2), key, min, max, from, to/by | at

    "landed_clear": _c_landed_clear,             # clearance (m, default 0.5), [expect false]
    "vision_landing": _c_vision_landing,         # by, [min_shift, max_shift]  (companion spot used)
    "no_collisions": _c_no_collisions,           # (never hit an obstacle's side)
}
_NEEDS_SCENARIO = {"landed_clear"}


def evaluate(scn, tel):
    results = []
    for c in scn["checks"]:
        kind = c.get("check")
        fn = CHECKS.get(kind)
        if fn is None:
            results.append({"check": kind, "ok": False, "detail": "unknown check type"})
            continue
        try:
            ok, detail = fn(tel, c, scn) if kind in _NEEDS_SCENARIO else fn(tel, c)
        except (KeyError, ValueError, TypeError) as e:
            ok, detail = False, "check error: %r" % (e,)
        results.append({"check": kind, "ok": bool(ok), "detail": detail, "spec": c})
    return results


# ---------------------------------------------------------------- dataset rows
def flatten(m, prefix="", out=None):
    """Nested telemetry -> flat dict (truth.pos.0, imu.0.accel.2, ...)."""
    if out is None:
        out = {}
    if isinstance(m, dict):
        for k, v in m.items():
            flatten(v, "%s%s." % (prefix, k), out)
    elif isinstance(m, list):
        for i, v in enumerate(m):
            if isinstance(v, dict) and "name" in v:
                flatten({kk: vv for kk, vv in v.items() if kk != "name"}, "%s%s." % (prefix, v["name"]), out)
            else:
                flatten(v, "%s%d." % (prefix, i), out)
    else:
        out[prefix[:-1]] = m
    return out


# ---------------------------------------------------------------- running
def schedule(client, scn):
    """Send setup commands and every timed event to the SITL (exact in simulated time)."""
    for o in (scn.get("world") or {}).get("obstacles", []):
        for cmd in terrain_of({"world": {"obstacles": [o]}}).commands():
            client.at(float(o.get("at", 0.0)), cmd)
    for cmd in scn["setup"]:
        client.at(0.0, cmd)
    for e in scn["events"]:
        client.at(float(e["t"]), e["cmd"])
    client.at(float(scn["duration"]), "quit")
    client.send("start")


def scenario_sitl_args(scn):
    args = ["--vehicle", str(scn["vehicle"])]
    if scn.get("mode") is not None:
        args += ["--mode", str(scn["mode"])]
    return args + [str(a) for a in scn.get("sitl_args", [])]


def run(scn, port=9100, sitl=None, speedup=0.0, seed=42, out_dir=None, run_id=None, quiet=False, wall_timeout=None):
    """Run one instantiated scenario; returns a result dict and writes CSV + JSON when out_dir is given."""
    from .sitl_client import SitlClient

    tag = run_id or scn["name"]
    log_path = os.path.join(out_dir, tag + ".sitl.log") if out_dir else os.devnull
    if out_dir:
        os.makedirs(out_dir, exist_ok=True)
    sitl_args = scenario_sitl_args(scn)
    companion = None
    if scn.get("companion"):
        kind = scn["companion"] if isinstance(scn["companion"], str) else scn["companion"].get("type")
        if kind != "vision_landing":
            raise ValueError("unknown companion %r" % (kind,))
        from .safe_landing import VisionLandingCompanion
        opts = scn["companion"] if isinstance(scn["companion"], dict) else {}
        cport = port + 1000
        sitl_args = sitl_args + ["--companion", str(cport)]
        companion = VisionLandingCompanion(terrain_of(scn, 0.0), cport, rate_hz=float(opts.get("rate_hz", 5.0)),
                                           seed=seed)
    client = SitlClient(port=port, sitl=sitl, sitl_args=sitl_args, speedup=speedup, seed=seed,
                        log_path=log_path)
    tel, acks = [], []
    client.start()
    try:
        if companion:
            client.at(0.0, "max_ahead 0.1")   # keep the SITL within 0.1 s of the companion
        schedule(client, scn)
        import time
        wall_limit = wall_timeout or (scn["duration"] / speedup * 2 + 30 if speedup > 0 else scn["duration"] + 60)
        start = time.time()
        if companion is None:
            raw = []
            while client.running() and time.time() - start < wall_limit:
                raw += client.recv_raw(timeout=0.2)   # parse later: keep up with a fast SITL
            raw += client.recv_raw(timeout=0.2)       # whatever was still queued
            msgs = client.parse(raw)
        else:
            msgs = _run_with_companion(client, companion, scn, start + wall_limit)
        for m in msgs:
            if m.get("type") == "telem":
                tel.append(m)
            elif m.get("type") == "ack":
                acks.append(m)
    finally:
        client.stop()
        if companion:
            companion.close()
    refused = [a for a in acks if not a["ok"]]
    checks = evaluate(scn, tel)
    for a in refused:
        checks.append({"check": "command", "ok": False, "detail": "SITL refused '%s': %s" % (a["cmd"], a["msg"])})
    if tel and tel[-1]["t"] < scn["duration"] - 1.0:
        checks.append({"check": "completed", "ok": False,
                       "detail": "telemetry stopped at t=%.1f of %.1f" % (tel[-1]["t"], scn["duration"])})
    result = {
        "scenario": scn["name"],
        "run_id": tag,
        "vehicle": scn["vehicle"],
        "seed": seed,
        "vars": scn.get("vars_resolved", {}),
        "events": scn["events"],
        "setup": scn["setup"],
        "checks": checks,
        "passed": all(c["ok"] for c in checks),
        "known_issue": scn.get("known_issue"),
        "samples": len(tel),
        "commands": [{"t": a["t"], "cmd": a["cmd"], "ok": a["ok"], "msg": a["msg"]} for a in acks],
    }
    if out_dir:
        write_dataset(os.path.join(out_dir, tag + ".csv"), tel, result)
        with open(os.path.join(out_dir, tag + ".json"), "w") as f:
            json.dump(result, f, indent=2, default=str)
    result["telemetry"] = tel
    return result


def _run_with_companion(client, companion, scn, deadline):
    """Process telemetry as it arrives: the companion sees each sample, and the SITL is held
    within 0.1 s of what we processed ("seen"), so the companion's replies arrive in time."""
    import time
    out = []
    seen = -1.0
    pending = sorted(((float(o.get("at", 0.0)), o) for o in scn["world"]["obstacles"] if float(o.get("at", 0.0)) > 0),
                     key=lambda x: x[0])
    while client.running() and time.time() < deadline:
        for m in client.parse(client.recv_raw(timeout=0.02)):
            if m.get("type") == "telem":
                while pending and pending[0][0] <= m["t"]:   # obstacles that appear later
                    companion.terrain.add({k: v for k, v in pending.pop(0)[1].items() if k != "at"})
                m["companion"] = dict(companion.on_telem(m))
                if m["t"] - seen >= 0.02:
                    seen = m["t"]
                    client.send("seen %.3f" % seen)
            out.append(m)
        companion.poll()
    out += list(client.parse(client.recv_raw(timeout=0.2)))
    return out


def write_dataset(path, tel, result):
    """One CSV row per telemetry sample, flat columns, plus labels (scenario, run, active faults)."""
    rows = [flatten(m) for m in tel]
    cols = []
    seen = set()
    for r in rows:
        for k in r:
            if k not in seen and k != "type":
                seen.add(k)
                cols.append(k)
    lead = ["t", "faults", "armed", "mode_name", "vehicle"]
    cols = [c for c in lead if c in seen] + [c for c in cols if c not in lead]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["scenario", "run_id"] + cols)
        for r in rows:
            w.writerow([result["scenario"], result["run_id"]] + [r.get(c, "") for c in cols])
