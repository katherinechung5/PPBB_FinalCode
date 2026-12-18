
# One cycle:
#   1. START     LED blinks START_DELAY_S (hands off) -> gyro calibrates.
#                First cycle only: sign-check spin + turn back to the start
#                direction. Heading 0 = the direction the robot was placed in.
#   2. OUT       Obstacle avoidance along the line to the enemy base (the
#                test_code_logic navigation), no time limit. The IR turret
#                sweeps 0 -> 180 -> 0 the whole time.
#   3. IR FOUND  Wheels stop the instant the turret sees it. Robot turns
#                straight to it (turret angle + gyro heading). No lock hold.
#   4. CHECK     Quick scan of just +-ALIGN_WINDOW_DEG (5 deg) around forward:
#                IR there -> one small turn to center it. Not there -> one
#                wider look. Nothing at all -> back to 2.
#   5. APPROACH  Drive straight at it (gyro holds the heading) until the
#                center ultrasonic reads APPROACH_STOP_CM (30 cm; going home
#                HOME_STOP_CM). Backs up if too close. IR lost on the way,
#                or something in the way -> back to 2.
#   6. AIM       (going out only) the same quick +-5 deg check, then:
#   7. SHOOT     Launch the ball.
#   8. TURN      Turn to heading 180 (opposite of the start direction).
#   9. HOME      Same as 2-6 but toward our base, and no shooting.
#  10. WAIT      Everything off, LED on, HOME_WAIT_S (1 s): pick the robot
#                up, reload, put it back facing the enemy base. -> 1.

import time
import config as cfg
import hardware as hw
import navigation as nav
import imu
import turret
import launcher as lc

# ---------- logging: console AND log.txt ----------
_logf = None
if cfg.LOG_TO_FILE:
    try:
        _logf = open("log.txt", "w")
    except OSError:
        _logf = None

def log(*args):
    line = " ".join(str(a) for a in args)
    print(line)
    if _logf:
        try:
            _logf.write("%7.2f %s\n" % (time.ticks_ms() / 1000, line))
            _logf.flush()
        except OSError:
            pass

nav.log = log
imu.log = log
turret.log = log

def _status(tag, action):
    x, y = nav.position()
    log("[%s] %-5s x=%4d y=%4d hdg=%4d" % (tag, action, x, y, nav.heading()))

# ------------------------------------------------------------------ helpers
def _blink(seconds):
    """Blink the LED for this long (the 'hands off' warning)."""
    end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        hw.led.toggle()
        time.sleep_ms(250)
    hw.led.off()

def startup(first):
    hw.safe_state()
    turret.forward()
    log("[START] cycle starting in %d s - hands off" % cfg.START_DELAY_S)
    _blink(cfg.START_DELAY_S)

    if first and cfg.USE_IMU:
        imu.init()
    if nav.using_imu():
        log("[IMU] hold still, calibrating...")
        imu.calibrate()
        if first and cfg.IMU_SIGN_CHECK:
            imu.check_sign()
    log("[IMU] heading source:", "GYRO" if nav.using_imu() else "TIME (no IMU)")

    # heading 0 = the direction the robot was PLACED in
    nav.reset_heading(imu.yaw() if nav.using_imu() else 0)
    nav.reset_position()
    if nav.using_imu() and abs(nav.heading()) > cfg.IMU_TURN_TOL_DEG:
        nav.turn_to(0)              # undo the sign-check spin

def _in_sector(bearing, outbound):
    """Is this IR on the correct side of the arena?"""
    center = 0 if outbound else 180
    return abs(nav.normalize(bearing - center)) <= cfg.TARGET_SECTOR_DEG

def _turret_for(bearing):
    """Turret angle that points at a world bearing from the current heading."""
    return turret.deg_for(nav.normalize(bearing - nav.heading()))

# ------------------------------------------------------- 2. traversal + scan
def traverse(outbound, ignore_ms=0):
    """Obstacle avoidance along the line (no time limit) while the turret
    scans. Returns the world bearing of a valid IR detection."""
    tag = "OUT" if outbound else "HOME"
    nav.clear_abort()
    turret.accept = lambda b: _in_sector(b, outbound) # ignore the wrong base
    turret.start(ignore_ms)
    nav.idle_hook = turret.tick # keep scanning during drives/turns/dodges
    drives = 0
    try:
        while True:
            goal = nav.line_heading(outbound)
            action = nav.step_toward(goal)
            turret.tick()
            if action == "DRIVE":
                drives += 1
            if action != "DRIVE" or drives % 10 == 0:
                _status(tag, action)

            if turret.found is not None: 
                t_deg, hdg, bearing = turret.found
                nav.idle_hook = None
                nav.clear_abort()
                nav.stop()
                log("[%s] IR at bearing %d (turret %d, heading %d) -> stop" %
                    (tag, bearing, t_deg, hdg))
                return bearing
    finally:
        nav.idle_hook = None
        nav.clear_abort()

# ----------------------------------------------------- 3-5. quick fix + check
def _local_scan():
    """Small scan around forward (used to re-aim during the approach).
    Turret angle at the center of the IR beam, or None."""
    return turret.center_scan(cfg.TURRET_FORWARD_DEG, cfg.LOCAL_SCAN_DEG,
                              cfg.LOCAL_SCAN_STEP)

def quick_align(tag):
    """Is the IR within ALIGN_WINDOW_DEG (5 deg) left/right of straight ahead?
    One quick scan of just that window. If the beam is there but not dead
    center, one small turn to center it. If it is NOT in the window, one
    wider look (ALIGN_WIDE_DEG) and one turn to it.
    Returns True when we face the IR, False if the IR is not there at all."""
    a = turret.center_scan(cfg.TURRET_FORWARD_DEG, cfg.ALIGN_WINDOW_DEG,
                           cfg.ALIGN_STEP_DEG)
    if a is not None and turret.last_clipped and turret.offset(a) != 0:
        # the beam runs off the edge of the +-5 window: it is NOT centered,
        # and this window cannot say by how much. Look wider.
        log("[%s] IR only at the edge of +-%d deg -> one wider look" %
            (tag, cfg.ALIGN_WINDOW_DEG))
        a = None
    elif a is None:
        log("[%s] IR not within +-%d deg -> one wider look" % (tag, cfg.ALIGN_WINDOW_DEG))
    if a is None:
        a = turret.center_scan(cfg.TURRET_FORWARD_DEG, cfg.ALIGN_WIDE_DEG,
                               cfg.LOCAL_SCAN_STEP)
        if a is None:
            turret.forward()
            log("[%s] no IR ahead" % tag)
            return False
    turret.forward()
    off = turret.offset(a) + cfg.SHOOT_OFFSET_DEG
    if abs(off) > cfg.AIM_TOL_DEG:
        log("[%s] IR %+.1f deg off -> one turn" % (tag, off))
        nav.pivot(off, cfg.AIM_TOL_DEG)
    else:
        log("[%s] IR %+.1f deg off -> aligned" % (tag, off))
    return True

# ------------------------------------------------------------- 6. approach
def _reaim():
    """IR dropped out while driving at it: stop, small scan around forward,
    turn to the IR. Returns the new heading to hold, or None if not found."""
    nav.stop()
    a = _local_scan()
    turret.forward()
    if a is None:
        return None
    log("[APPROACH] re-aim: IR at turret %d -> turning %+d" %
        (a, turret.offset(a)))
    nav.pivot(turret.offset(a))
    nav.wait(cfg.TURRET_SETTLE_MS)
    return nav.heading()

def _looks_like_wall(l, c, r):
    """A base is a wide wall: the 45-degree side sensors see it too, at a
    distance similar to the center one (about 1.4x when square to it). A
    small obstacle in front leaves both side sensors seeing past it."""
    limit = c * cfg.WALL_SIDE_RATIO + cfg.WALL_SIDE_SLACK_CM
    return l <= limit or r <= limit

def _back_to_range(c, stop_cm):
    """Too close (e.g. center reads 20 with APPROACH_STOP_CM 60): reverse
    straight back until the center sensor reads APPROACH_STOP_CM, as long as
    nothing is closer than REAR_MIN_CM behind us. Returns the final reading."""
    log("[APPROACH] too close (%d cm) -> backing up to %d cm" % (c, stop_cm))
    start = time.ticks_ms()
    while True:
        bl, bc, br = hw.back_distances()
        if min(bl, bc, br) < cfg.REAR_MIN_CM:
            nav.stop()
            log("[APPROACH] something %d cm behind -> stop backing up here" %
                min(bl, bc, br))
            break
        if time.ticks_diff(time.ticks_ms(), start) > cfg.BACKUP_MAX_MS:
            nav.stop()
            log("[APPROACH] backed up for %d ms, stopping here" % cfg.BACKUP_MAX_MS)
            break
        nav.backward()
        nav.wait(40)
        c = hw.distance(cfg.FRONT_CENTER)
        if stop_cm <= c < 999:
            nav.stop()
            break
    log("[APPROACH] now %d cm from the base" % c)
    return c

def approach(hold, stop_cm, backup=True):
    """Drive straight on heading hold (turret forward) until the center
    ultrasonic reads APPROACH_STOP_CM. Returns "ARRIVED", "LOST",
    "BLOCKED" or "TIMEOUT".

    The IR is only straight ahead if we aimed perfectly, and any small error
    grows as we get closer. So when the IR drops out, we stop and re-aim
    (small scan) instead of giving up at once. Only if the re-aim finds
    nothing (or we had to re-aim too often) do we go back to traversal."""
    turret.forward()
    misses = 0
    reaims = 0
    start = time.ticks_ms()
    while True:
        l, c, r = hw.front_distances()
        if c <= stop_cm:
            nav.stop()
            if backup and c < stop_cm - cfg.RANGE_TOL_CM:
                c = _back_to_range(c, stop_cm)
                l, _, r = hw.front_distances()
            if cfg.WALL_CHECK and not _looks_like_wall(l, c, r):
                log("[APPROACH] %d cm ahead is a small obstacle, not the base "
                    "(L=%d R=%d) -> traversal to go around it" % (c, l, r))
                return "BLOCKED"
            log("[APPROACH] arrived: center %d cm (L=%d R=%d)" % (c, l, r))
            return "ARRIVED"
        if l < cfg.SIDE_CLOSE_CM or r < cfg.SIDE_CLOSE_CM:
            nav.stop()
            log("[APPROACH] something beside us (L=%d R=%d) -> traversal" % (l, r))
            return "BLOCKED"
        if turret.sees():
            misses = 0
        else:
            misses += 1
            if misses >= cfg.APPROACH_MISSES:
                new = _reaim() if reaims < cfg.APPROACH_MAX_REAIMS else None
                if new is None:
                    log("[APPROACH] IR lost -> traversal")
                    return "LOST"
                hold = new
                reaims += 1
                misses = 0
        if time.ticks_diff(time.ticks_ms(), start) > cfg.APPROACH_TIMEOUT_S * 1000:
            nav.stop()
            log("[APPROACH] timeout -> traversal")
            return "TIMEOUT"
        nav.drive_pulse(cfg.DRIVE_MS, hold, cfg.APPROACH_POWER)

# ------------------------------------------------------- one leg (out / home)
def go_to_ir(outbound):
    """Steps 2-6 until we are parked at the right distance from the right IR
    (and, going out, aligned to shoot)."""
    tag = "OUT" if outbound else "HOME"
    stop_cm = cfg.APPROACH_STOP_CM if outbound else cfg.HOME_STOP_CM
    ignore = 0
    while True:
        bearing = traverse(outbound, ignore)          # 2. (stops the instant IR is seen)
        ignore = cfg.IGNORE_AFTER_FAIL_MS             # (used if anything below fails)
        turret.forward()                              # 3. quick fix: face the IR
        nav.turn_to(bearing)
        if not quick_align(tag):                      # 4. IR within +-5 deg?
            log("[%s] IR gone -> back to traversal" % tag)
            continue
        if not outbound and cfg.HOME_MID_ALIGN_CM > stop_cm:
            # going home: stop once on the way in and re-center on the beacon,
            # so a small angle error does not become a sideways miss at the wall
            result = approach(nav.heading(), cfg.HOME_MID_ALIGN_CM, backup=False)
            if result != "ARRIVED":
                continue
            if not quick_align("HOME"):
                continue
        result = approach(nav.heading(), stop_cm)     # 5. ultrasonic distance
        if result != "ARRIVED":
            continue
        if outbound and not quick_align("AIM"):       # 6. still within +-5? then shoot
            log("[AIM] IR gone at the base -> back to traversal")
            continue
        if not outbound:
            quick_align("PARK")                       # end square to our beacon
        return

# ------------------------------------------------------------------ run
try:
    first = True
    cycle = 0
    while True:
        cycle += 1
        log("========== CYCLE %d ==========" % cycle)
        startup(first)
        first = False

        go_to_ir(outbound=True) 
        log("[SHOOT] heading %d" % nav.heading()) 
        lc.fire()
        log("[SHOOT] done")

        log("[TURN] to heading 180") 
        nav.turn_to(180)

        go_to_ir(outbound=False) 

        nav.stop()
        hw.safe_state()
        turret.forward()
        hw.led.on()
        log("[WAIT] home. %d s to pick up, reload and re-place" % cfg.HOME_WAIT_S)
        time.sleep(cfg.HOME_WAIT_S)
        hw.led.off()

except KeyboardInterrupt:
    log("stopped by user")

finally:
    nav.idle_hook = None
    nav.stop()
    hw.shutdown()
