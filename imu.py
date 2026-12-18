from machine import Pin, I2C
import time
import config as cfg
import hardware as hw

ok = False
_i2c = None
_bias = 0.0
_yaw = 0.0
_now_rate = 0.0
_last = time.ticks_us()
_sign = cfg.IMU_SIGN
log = print 
GYRO_SCALE = 65.5


def init():
    """Find and set up the MPU-6050. Returns True if it is there."""
    global ok, _i2c
    ok = False
    try:
        _i2c = I2C(cfg.IMU_I2C_ID, sda=Pin(cfg.IMU_SDA), scl=Pin(cfg.IMU_SCL),
                   freq=400000)
        if cfg.IMU_ADDR not in _i2c.scan():
            log("[IMU] MPU-6050 NOT FOUND at 0x%x (SDA=GP%d SCL=GP%d)"
                  % (cfg.IMU_ADDR, cfg.IMU_SDA, cfg.IMU_SCL))
            return False
        _i2c.writeto_mem(cfg.IMU_ADDR, 0x6B, b'\x00')
        _i2c.writeto_mem(cfg.IMU_ADDR, 0x1A, b'\x03')
        _i2c.writeto_mem(cfg.IMU_ADDR, 0x1B, b'\x08')
        time.sleep_ms(100)
        ok = True
    except OSError as e:
        log("[IMU] init failed:", e)
    return ok


def _rate():
    """Turn rate in deg/s, + = clockwise. Chip flat, Z up: its + is CCW."""
    d = _i2c.readfrom_mem(cfg.IMU_ADDR, 0x47, 2)
    v = (d[0] << 8) | d[1]
    if v > 32767:
        v -= 65536
    return -_sign * v / GYRO_SCALE


def calibrate(samples=300):
    """Robot MUST be still. Measures the gyro's resting drift (bias)."""
    global _bias, _yaw, _last
    if not ok:
        return
    total = 0.0
    for _ in range(samples):
        total += _rate()
        time.sleep_ms(5)
    _bias = total / samples
    _yaw = 0.0
    _last = time.ticks_us()
    log("[IMU] bias %.3f deg/s" % _bias)


def update():
    global _yaw, _last, _now_rate
    if not ok:
        return
    now = time.ticks_us()
    dt = time.ticks_diff(now, _last) / 1e6
    _last = now
    try:
        r = _rate() - _bias
        _yaw += (r + _now_rate) * 0.5 * dt
        _now_rate = r
    except OSError:
        pass


def rate():
    """How fast we are turning right now, deg/s (+ = right)."""
    return _now_rate


def yaw():
    return _yaw


def wait(ms):
    """sleep_ms that keeps the heading up to date."""
    t = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t) < ms:
        update()
        time.sleep_ms(5)


def check_sign():
    """Spin RIGHT briefly. If the gyro says we went left, the chip is mounted
    upside down: flip the sign. (main.py turns back.) If the gyro barely moved,
    something is wrong, so turn the IMU off (time-based heading is used)."""
    global _sign, _yaw, _bias, ok
    if not ok:
        return
    start = _yaw
    hw.spin_right()
    wait(250)
    hw.stop()
    wait(500)
    turned = _yaw - start
    log("[IMU] sign check: spun right, gyro saw %.1f deg" % turned)
    if abs(turned) < 5:
        log("[IMU] gyro barely moved -> IMU OFF, using time-based heading")
        ok = False
        return
    if turned < 0:
        _sign = -_sign
        _bias = -_bias
        _yaw = start - turned
        log("[IMU] chip is upside down -> sign flipped. "
              "Set IMU_SIGN = %d in config.py to skip this" % _sign)
    # main.py turns back to the start direction with the gyro (nav.turn_to)