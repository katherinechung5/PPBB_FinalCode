# Driving with a sense of direction AND position.
#
# The enemy base sits straight ahead of our dock, so the ideal path is one
# straight line . Obstacles push us off that line. We keep
# track of how far off it we are, so after dodging we know which way to steer.
# i.e. dodge right -> we are now right of the line -> the base is to our LEFT.
#
# Heading comes from the MPU-6050 gyro (imu.py) when it is connected.
#   - turns stop when the gyro says the angle is reached
#   - driving forward steers itself to HOLD a heading (straight line)
#   - dodges are measured
#
# Position is always from time: how long we drove forward (DRIVE_SPEED_CMS).
# It drifts, and that is fine: it only has to get us roughly back on the line
# so the IR sweep can see the base. The IR then does the precise aiming.

import time, math
import config as cfg
import hardware as hw
import imu

_heading = 0.0
_x = 0.0
_y = 0.0
_motion = 0 
_since = time.ticks_ms()
_commit = 0 
_hold = 0.0 
_last_dodge = 0 
_offset = 0.0 

idle_hook = None

def _idle():
    if idle_hook is not None:
        _sync()
        idle_hook()

_abort = False

def request_abort():
    global _abort
    _abort = True
    stop()

def clear_abort():
    global _abort
    _abort = False

def using_imu():
    return cfg.USE_IMU and imu.ok

def _sync():
    """Read the gyro and refresh the heading (IMU mode only)."""
    global _heading
    if using_imu():
        imu.update()
        _heading = normalize(_offset + imu.yaw())

def _wait(ms, hold=None, power=1.0):
    """sleep_ms that keeps heading + position up to date. If hold is given
    and the IMU is on, steer the wheels to keep that heading meanwhile."""
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < ms:
        if using_imu():
            _sync()
            _account()
            if hold is not None and _motion == 1:
                _steer(hold, power)
            elif hold is not None and _motion == -1:
                _steer_back(hold)
        _idle()
        if _abort:
            break
        time.sleep_ms(5)

def wait(ms):
    """Stand (or keep driving) for ms while tracking heading."""
    _wait(ms)

def drive_pulse(ms, hold, power=1.0):
    """Drive forward for ms at power (0..1), steering with the gyro to keep
    heading hold. No obstacle checks: the caller does those. Motors stay on
    afterwards."""
    forward()
    hw.drive(cfg.LEFT_TRIM * power, cfg.RIGHT_TRIM * power)
    _wait(ms, hold, power)

def _steer(hold, power=1.0):
    """Forward with LEFT_TRIM/RIGHT_TRIM (x power) as the base, then slow one
    wheel to turn back toward hold. Drifted left of hold -> slow the right wheel."""
    err = normalize(hold - _heading)    # + = need to go right
    lp, rp = cfg.LEFT_TRIM * power, cfg.RIGHT_TRIM * power
    if abs(err) > cfg.HOLD_DEADBAND_DEG:
        corr = min(cfg.HOLD_MAX_CORR, cfg.HOLD_KP * (abs(err) - cfg.HOLD_DEADBAND_DEG))
        if err > 0:
            rp -= corr
        else:
            lp -= corr
    hw.drive(lp, rp)

def _steer_back(hold):
    """Reversing while keeping the nose on heading hold. In reverse, slowing
    the LEFT wheel swings the nose RIGHT (and the other way round)."""
    err = normalize(hold - _heading)    # + = nose needs to go right
    lp, rp = cfg.LEFT_TRIM, cfg.RIGHT_TRIM
    if abs(err) > cfg.HOLD_DEADBAND_DEG:
        corr = min(cfg.HOLD_MAX_CORR, cfg.HOLD_KP * (abs(err) - cfg.HOLD_DEADBAND_DEG))
        if err > 0:
            lp -= corr
        else:
            rp -= corr
    hw.drive_back(lp, rp)

def reverse_pulse(ms, hold):
    """Reverse for ms while the gyro keeps the nose pointing at hold."""
    backward()
    _wait(ms, hold)

# ------------------------------------------------------------ state access
def reset_heading(value=0.0):
    global _heading, _offset
    if using_imu():
        imu.update()
        _offset = value - imu.yaw()
    _heading = value

def reset_position():
    global _x, _y, _commit
    _x = 0.0; _y = 0.0; _commit = 0

def heading():
    return _heading

def position():
    return _x, _y

def normalize(deg):
    """Fold any angle into -180..180."""
    while deg > 180:
        deg -= 360
    while deg < -180:
        deg += 360
    return deg

# ------------------------------------------------- driving + dead reckoning

def _account():
    """Add the distance driven since the last motor change to x, y."""
    global _x, _y, _since
    now = time.ticks_ms()
    if _motion != 0:
        d = _motion * cfg.DRIVE_SPEED_CMS * time.ticks_diff(now, _since) / 1000
        r = math.radians(_heading)
        _x += d * math.cos(r)
        _y += d * math.sin(r)
    _since = now

def stop():
    global _motion
    _sync()
    _account()
    hw.stop()
    _motion = 0

def pause():
    """Stop and wait a moment (protects the motor driver on direction changes)."""
    stop()
    _wait(cfg.SWITCH_PAUSE_MS)

def forward():
    """Start (or keep) driving forward. Motors stay on after this returns."""
    global _motion
    if _motion == -1:
        pause()
    _account()
    hw.forward()
    _motion = 1

def backward():
    global _motion
    if _motion == 1:
        pause()
    _account()
    hw.backward()
    _motion = -1

log = print 


_coast_s = cfg.IMU_TURN_EARLY_DEG / cfg.TURN_RATE_DPS

def _spin_until(target):
    """One spin toward target yaw: full power far away, IMU_SLOW_POWER in the
    last IMU_SLOW_ZONE_DEG, motors off early by the predicted coast."""
    global _coast_s
    remaining = target - imu.yaw()
    d = 1 if remaining > 0 else -1
    slow = abs(remaining) <= cfg.IMU_SLOW_ZONE_DEG
    power = cfg.IMU_SLOW_POWER if slow else 1.0
    t = time.ticks_ms()
    ramp_t = t
    limit = int(abs(remaining) / cfg.TURN_RATE_DPS * 1000) * 3 + 800 
    while time.ticks_diff(time.ticks_ms(), t) < limit:
        if d > 0:
            hw.spin_right(power)
        else:
            hw.spin_left(power)
        imu.update()
        rate = imu.rate() * d 
        to_go = (target - imu.yaw()) * d
        if to_go <= max(0.0, rate) * _coast_s: 
            break
        if not slow and to_go <= cfg.IMU_SLOW_ZONE_DEG:
            slow = True
            power = min(power, cfg.IMU_SLOW_POWER)
        if rate < 20 and time.ticks_diff(time.ticks_ms(), ramp_t) > 100:
            power = min(1.0, power + 0.1)
            ramp_t = time.ticks_ms()
        _idle()
        if _abort:
            hw.stop()
            return
        time.sleep_ms(2)
    rate_at_stop = max(0.0, imu.rate() * d)
    hw.stop()
    at_stop = imu.yaw()
    _wait(cfg.IMU_SETTLE_MS)
    coasted = (imu.yaw() - at_stop) * d
    if rate_at_stop > 40 and 0 <= coasted < 60:
        k = coasted / rate_at_stop
        _coast_s = 0.6 * _coast_s + 0.4 * min(0.3, k)

def _pivot_imu(deg, tol=None):
    """Turn by deg using the gyro: one main spin, then up to IMU_TURN_FIXES
    small corrections if it over- or undershot (until within tol degrees)."""
    if tol is None:
        tol = cfg.IMU_TURN_TOL_DEG
    pause()
    target = imu.yaw() + deg
    spins = 0
    for _ in range(1 + cfg.IMU_TURN_FIXES):
        if _abort or abs(target - imu.yaw()) <= tol:
            break
        _spin_until(target)
        spins += 1
    log("    turn %+d: off by %+.1f after %d spin(s), coast %d ms" %
        (deg, imu.yaw() - target, spins, _coast_s * 1000))

def pivot(deg, tol=None):
    """Turn in place by deg (positive = right) and update the heading estimate.
    tol: how close is close enough (IMU only, default IMU_TURN_TOL_DEG)."""
    global _heading
    if deg == 0:
        return
    if using_imu():
        _pivot_imu(deg, tol)
        return
    ms = int(abs(deg) / cfg.TURN_RATE_DPS * 1000) + cfg.PIVOT_STARTUP_MS
    if ms < cfg.MIN_PIVOT_MS:
        ms = cfg.MIN_PIVOT_MS
    pause()
    if deg > 0:
        hw.spin_right()
    else:
        hw.spin_left()
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < ms:
        _idle()
        if _abort:
            break
        time.sleep_ms(2)
    hw.stop()
    _heading = normalize(_heading + deg * min(1, time.ticks_diff(time.ticks_ms(), t) / ms))

def turn_to(goal):
    """Pivot the short way round until we face goal."""
    pivot(normalize(goal - _heading))

# ------------------------------------------------------- the straight line
def line_heading(toward_enemy=True):
    """Heading that steers us back onto the dock-to-base line.

    Aims at a point LINE_LOOKAHEAD_CM further along the line. On the line this
    is straight ahead (0, or 180 going home). The further off the line we are,
    the harder it turns back, capped at LINE_MAX_DEG.
    Example: 30 cm right of the line, lookahead 60 -> heading about -27 (left).
    """
    if toward_enemy:
        a = math.degrees(math.atan2(-_y, cfg.LINE_LOOKAHEAD_CM))
        return max(-cfg.LINE_MAX_DEG, min(cfg.LINE_MAX_DEG, a))
    # going home we face ~180, so steering left/right flips
    a = math.degrees(math.atan2(_y, cfg.LINE_LOOKAHEAD_CM))
    a = max(-cfg.LINE_MAX_DEG, min(cfg.LINE_MAX_DEG, a))
    return normalize(180 + a)

# ------------------------------------------------------ obstacle avoidance
def _back_off():
    """All three FRONT sensors blocked. Reverse if the three REAR sensors are
    clear, then swing away."""
    bl, bc, br = hw.back_distances()
    if min(bl, bc, br) > cfg.CLOSE_CM:
        backward()
        _wait(cfg.BACKUP_MS)
        stop()
    # swing toward whichever side had more room behind us
    pivot(cfg.BACKOUT_DEG if br > bl else -cfg.BACKOUT_DEG)

def _blocked(l, c, r):
    """Which front sensors count as blocked. The center sensor looks straight
    down our path, so it reacts early (CLOSE_CM). The side sensors react only
    when something is really close (SIDE_CLOSE_CM) - otherwise an obstacle we
    are already driving past keeps triggering new dodges."""
    return l < cfg.SIDE_CLOSE_CM, c < cfg.CLOSE_CM, r < cfg.SIDE_CLOSE_CM

def decide(l, c, r):
    """What to do about the front sensor readings (cm). Returns one of:
    "BACK"  - all three blocked: reverse out
    "LEFT"  - turn left        "RIGHT" - turn right
    "GAP"   - both sides blocked, ahead clear: drive straight through
    "CLEAR" - nothing in the way
    """
    lb, cb, rb = _blocked(l, c, r)
    if lb and cb and rb:
        return "BACK"
    if cb: 
        if lb:
            return "RIGHT" 
        if rb:
            return "LEFT" 
        return "LEFT" if l > r else "RIGHT" 
    if lb and rb:
        return "GAP"
    if lb:
        return "RIGHT"
    if rb:
        return "LEFT"
    return "CLEAR"

def _evade(direction, goal=None):
    """Spin away from an obstacle (direction +1 = right, -1 = left) only until
    the path ahead is clear, plus a small safety margin. Then commit to
    driving past it before steering back toward the line.

    Two limits stop a wide obstacle from turning us into a U-turn:
      - with the gyro, spin at EVADE_SPIN_POWER (slower), so the sensors
        notice "clear" before we have spun far past it, and coast less
      - never end up more than EVADE_MAX_OFF_GOAL_DEG away from goal. If
        we already are, dodge the OTHER way instead of turning further."""
    global _heading, _commit, _hold, _last_dodge
    pause()
    max_turn = cfg.EVADE_MAX_DEG
    if goal is not None and using_imu():
        base = 0 if abs(normalize(goal)) <= 90 else 180
        off = normalize(_heading - base) * direction 
        allowed = cfg.EVADE_MAX_OFF_GOAL_DEG - off
        if allowed < cfg.EVADE_MARGIN_DEG:
            log("    dodge %s would turn us >%d deg off course -> dodge %s instead" %
                ("right" if direction > 0 else "left", cfg.EVADE_MAX_OFF_GOAL_DEG,
                 "left" if direction > 0 else "right"))
            direction = -direction
        else:
            # leave room for the margin AND the coasting after the motors stop
            coast = cfg.EVADE_SPIN_POWER * cfg.TURN_RATE_DPS * _coast_s
            max_turn = max(5, min(max_turn, allowed - cfg.EVADE_MARGIN_DEG - coast))
    power = cfg.EVADE_SPIN_POWER if using_imu() else 1.0
    start = time.ticks_ms()
    yaw0 = imu.yaw()
    if direction > 0:
        hw.spin_right(power)
    else:
        hw.spin_left(power)
    if using_imu():
        max_ms = 3000 
    else:
        max_ms = int(cfg.EVADE_MAX_DEG / cfg.TURN_RATE_DPS * 1000)
    while time.ticks_diff(time.ticks_ms(), start) < max_ms:
        if using_imu():
            imu.update()
            if abs(imu.yaw() - yaw0) >= max_turn:
                break
            if (power < 1.0 and abs(imu.yaw() - yaw0) < 2 and
                    time.ticks_diff(time.ticks_ms(), start) > 250):
                power = 1.0
                if direction > 0:
                    hw.spin_right()
                else:
                    hw.spin_left()
        lb, cb, rb = _blocked(*hw.front_distances()) 
        if using_imu():
            imu.update()
        _idle()
        if _abort: 
            hw.stop()
            _sync()
            _hold = _heading
            _commit = cfg.EVADE_COMMIT_STEPS
            return
        leading = lb if direction < 0 else rb
        if not (cb or leading):
            break
    if using_imu():
        y1 = imu.yaw()
        t = time.ticks_ms()
        while (abs(imu.yaw() - y1) < cfg.EVADE_MARGIN_DEG and
               time.ticks_diff(time.ticks_ms(), t) < 300):
            imu.update()
            _idle()
            if _abort:
                break
            time.sleep_ms(2)
        hw.stop()
        _wait(cfg.IMU_SETTLE_MS) 
    else:
        time.sleep_ms(int(cfg.EVADE_MARGIN_DEG / cfg.TURN_RATE_DPS * 1000))
        hw.stop()
        spun_ms = time.ticks_diff(time.ticks_ms(), start) - cfg.PIVOT_STARTUP_MS
        turned = cfg.TURN_RATE_DPS * max(0, spun_ms) / 1000
        _heading = normalize(_heading + direction * turned)
    _hold = _heading
    _commit = cfg.EVADE_COMMIT_STEPS
    _last_dodge = direction

def step_toward(goal):
    """One slice of goal-directed driving.

    Obstacles always win over the goal heading. After a dodge we drive on for
    a few steps to get past the obstacle, then steer back toward goal.
    Only the FRONT sensors are used here; the rear ones are only checked in
    _back_off, before reversing.
    With the IMU, each forward pulse steers itself to hold a heading, so the
    robot actually drives straight instead of slowly curving.
    Returns "DRIVE", "TURN" or "EVADE".
    """
    global _commit, _hold
    _sync()
    l, c, r = hw.front_distances()
    d = decide(l, c, r)
    _sync()

    if _commit > 0 and c >= cfg.CLOSE_CM:
        trailing = l if _last_dodge > 0 else r
        leading = r if _last_dodge > 0 else l
        if (leading >= cfg.SIDE_CLOSE_CM and
                cfg.TRAIL_CLOSE_CM <= trailing < cfg.SIDE_CLOSE_CM):
            _commit -= 1
            forward()
            _wait(cfg.DRIVE_MS, _hold)
            return "DRIVE"

    if d == "BACK":
        _back_off()
        _hold = _heading
        _commit = cfg.EVADE_COMMIT_STEPS
        return "EVADE"
    if d == "LEFT":
        _evade(-1, goal)
        return "EVADE"
    if d == "RIGHT":
        _evade(+1, goal)
        return "EVADE"
    if d == "GAP":
        forward() 
        _wait(cfg.DRIVE_MS, _hold if _commit > 0 else _heading)
        return "DRIVE"

    if _commit > 0: 
        _commit -= 1
        hold = _hold 
    else:
        err = normalize(goal - _heading)
        side = r if err > 0 else l
        if abs(err) > cfg.HOLD_DEADBAND_DEG and side < cfg.PASS_CLEAR_CM:
            hold = _heading
        elif abs(err) > cfg.ALIGN_TOL_DEG:
            pivot(max(-cfg.NUDGE_DEG, min(cfg.NUDGE_DEG, err)))
            return "TURN"
        else:
            hold = goal 

    forward()
    _wait(cfg.DRIVE_MS, hold)
    return "DRIVE"

def drive_straight_ms(ms):
    """Timed forward run that still aborts if something appears in front."""
    _sync()
    hold = _heading
    start = time.ticks_ms()
    forward()
    while time.ticks_diff(time.ticks_ms(), start) < ms:
        if any(_blocked(*hw.front_distances())):
            stop()
            return False
        _wait(10, hold)
    stop()
    return True

def back_up_ms(ms):
    backward()
    _wait(ms)
    stop()
