# IR turret: sweeps 0 -> 180 -> 0 -> ... looking for IR, without ever
# blocking. tick() is called every few ms (from navigation's idle hook and
# from main.py's loops). Each tick moves the turret a little according to
# how much time passed, and checks the IR.
#
# When IR is seen IR_DETECT_HITS ticks in a row, the turret STOPS where it is
# and `found` is set to (turret_deg, robot_heading_at_that_moment).
# From those two numbers main.py works out where the IR is in the arena:
#     bearing = heading + offset(turret_deg)
# That bearing stays correct even if the robot keeps moving or turning
# afterwards, because the gyro tracks the robot's heading.

import time
import config as cfg
import hardware as hw
import navigation as nav

log = print 

found = None 
accept = None 
_scanning = False
_angle = float(cfg.TURRET_FORWARD_DEG)
_dir = 1
_last = time.ticks_ms()
_hits = 0
_ignore_until = time.ticks_ms()
_thr = None
_thr_t = 0


_SIDE = -1 if cfg.TURRET_ZERO_IS_RIGHT else 1

def offset(turret_deg):
    """Turret angle -> degrees right of the robot's nose (+ right, - left)."""
    return _SIDE * (turret_deg - cfg.TURRET_FORWARD_DEG)

def deg_for(rel):
    """Degrees right of the nose -> turret angle."""
    return cfg.TURRET_FORWARD_DEG + _SIDE * rel


def threshold():
    """The knob's threshold, re-read every IR_POT_REFRESH_MS."""
    global _thr, _thr_t
    now = time.ticks_ms()
    if _thr is None or time.ticks_diff(now, _thr_t) > cfg.IR_POT_REFRESH_MS:
        _thr = hw.ir_threshold()
        _thr_t = now
    return _thr


def sees():
    """True if the photodiode is above the knob threshold."""
    return hw.ir_strength() > threshold()


def point(deg):
    """Stop scanning and aim the turret at deg (0..180)."""
    global _scanning, _angle
    _scanning = False
    _angle = max(cfg.TURRET_MIN_DEG, min(cfg.TURRET_MAX_DEG, deg))
    hw.set_turret(_angle)


def forward():
    point(cfg.TURRET_FORWARD_DEG)


def start(ignore_ms=0):
    """Start (or resume) scanning from wherever the turret is. For ignore_ms
    the turret sweeps but detections are ignored."""
    global _scanning, found, _hits, _last, _ignore_until
    found = None
    _hits = 0
    _scanning = True
    _last = time.ticks_ms()
    _ignore_until = time.ticks_add(_last, ignore_ms)


def scanning():
    return _scanning


def tick():
    """Move the turret a step and check the IR. Cheap to call often."""
    global _angle, _dir, _last, _hits, found, _scanning, _ignore_until
    if not _scanning:
        return
    now = time.ticks_ms()
    dt = time.ticks_diff(now, _last)
    if dt < cfg.TURRET_TICK_MS:
        return
    _last = now

    # check the IR at the position the turret has been sitting at
    if time.ticks_diff(now, _ignore_until) >= 0 and sees():
        _hits += 1
        if _hits < cfg.IR_DETECT_HITS:
            return 
        _hits = 0
        hdg = nav.heading()
        bearing = nav.normalize(hdg + offset(_angle))
        if accept is not None and not accept(bearing):
            log("[TURRET] IR at bearing %d is the WRONG side - ignored" % bearing)
            _ignore_until = time.ticks_add(now, 400) 
        else:
            found = (_angle, hdg, bearing)
            _scanning = False 
            nav.request_abort()
            log("[TURRET] IR detected at turret %d deg, robot heading %d" %
                (_angle, hdg))
            return
    else:
        _hits = 0

    # move on: bounce between TURRET_MIN_DEG and TURRET_MAX_DEG
    _angle += _dir * cfg.TURRET_SWEEP_DPS * min(dt, 100) / 1000
    if _angle >= cfg.TURRET_MAX_DEG:
        _angle = cfg.TURRET_MAX_DEG
        _dir = -1
    elif _angle <= cfg.TURRET_MIN_DEG:
        _angle = cfg.TURRET_MIN_DEG
        _dir = 1
    hw.set_turret(_angle)


last_clipped = False

def center_scan(center_deg, half_deg, step_deg):
    """Robot stopped: step the turret from center-half to center+half, reading
    the IR at each step. Returns the turret angle in the MIDDLE of the beam
    (between the first and last angle that saw it, around the strongest
    reading), or None if nothing was above the threshold.

    The middle of the beam is a much better aim than the strongest single
    reading (noisy) or the angle where the sweep first caught it (that is
    the beam's EDGE, and also off by the servo's lag while sweeping)."""
    lo = max(cfg.TURRET_MIN_DEG, center_deg - half_deg)
    hi = min(cfg.TURRET_MAX_DEG, center_deg + half_deg)
    thr = threshold()
    point(lo)
    nav.wait(cfg.TURRET_SETTLE_MS)
    angles, vals = [], []
    a = lo
    while a <= hi:
        point(a)
        nav.wait(cfg.SCAN_SETTLE_MS)
        angles.append(a)
        vals.append(hw.ir_strength())
        a += step_deg
    best = max(range(len(vals)), key=lambda i: vals[i])
    if vals[best] <= thr:
        return None
    i = j = best
    while i > 0 and vals[i - 1] > thr:
        i -= 1
    while j < len(vals) - 1 and vals[j + 1] > thr:
        j += 1
    global last_clipped

    last_clipped = (i == 0 or j == len(vals) - 1) and len(vals) > 1
    mid = (angles[i] + angles[j]) / 2
    log("[SCAN] IR from turret %d to %d -> center %d (peak %d, threshold %d)" %
        (angles[i], angles[j], mid, vals[best], thr))
    return mid
