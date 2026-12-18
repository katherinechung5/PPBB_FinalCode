from machine import Pin, PWM, ADC, time_pulse_us
import time
import config as cfg

led = Pin("LED", Pin.OUT)

# ---------- Gate servo ----------
gate = PWM(Pin(cfg.GATE_PIN)); gate.freq(50)

def _servo_us(deg):
    return 500 + deg * 2000 / 180 # 0 deg = 500 us, 180 deg = 2500 us

def set_gate(deg):
    gate.duty_ns(int(_servo_us(deg)) * 1000)

def gate_close():
    set_gate(cfg.GATE_CLOSED)

def gate_open():
    set_gate(cfg.GATE_OPEN)

gate_close() # park the gate at 0 deg before anything else runs

# ---------- Flywheels ----------
fw_ena = PWM(Pin(cfg.FLY_ENA)); fw_ena.freq(1000)
fw_in1 = Pin(cfg.FLY_IN1, Pin.OUT)
fw_in2 = Pin(cfg.FLY_IN2, Pin.OUT)

def flywheels_on():
    fw_in1.value(1 if cfg.FLY_DIR > 0 else 0)
    fw_in2.value(1 if cfg.FLY_DIR < 0 else 0)
    for i in range(1, 11): # ramp over ~0.5 s
        fw_ena.duty_u16(int(cfg.FLY_SPEED * 65535 * i / 10))
        time.sleep_ms(50)

def flywheels_off():
    fw_ena.duty_u16(0)
    fw_in1.value(0); fw_in2.value(0)

flywheels_off() # flywheels off from the start too

# ---------- IR turret servo ----------
turret = PWM(Pin(cfg.TURRET_PIN)); turret.freq(50)

def set_turret(deg):
    deg = max(0, min(180, deg))
    turret.duty_ns(int(_servo_us(deg)) * 1000)

set_turret(cfg.TURRET_FORWARD_DEG) # look straight ahead from the start

# ---------- IR detector ----------
ir_sensor = ADC(cfg.IR_SENSOR_ADC)
ir_pot = ADC(cfg.IR_POT_ADC)

def _avg(adc, samples):
    return sum(adc.read_u16() for _ in range(samples)) / samples

def ir_strength():
    """Averaged photodiode reading. Higher = more IR."""
    return _avg(ir_sensor, cfg.IR_SAMPLES)

def ir_threshold():
    """The knob setting (same scale as ir_strength). Turn the knob with
    test_tune_ir.py running to set it."""
    v = _avg(ir_pot, 30)
    time.sleep_ms(5)
    _avg(ir_sensor, 2)
    return v

# ---------- Ultrasonic sensors ----------
trigs = {k: Pin(t, Pin.OUT) for k, (t, e) in cfg.US_PINS.items()}
echos = {k: Pin(e, Pin.IN) for k, (t, e) in cfg.US_PINS.items()}

def distance(k):
    trigs[k].value(0); time.sleep_us(2)
    trigs[k].value(1); time.sleep_us(10); trigs[k].value(0)
    t = time_pulse_us(echos[k], 1, 12000)
    time.sleep_ms(15)
    return 999 if t < 0 else t / 58 

def front_distances():
    return (distance(cfg.FRONT_LEFT),
            distance(cfg.FRONT_CENTER),
            distance(cfg.FRONT_RIGHT))

def back_distances():
    return (distance(cfg.BACK_LEFT),
            distance(cfg.BACK_CENTER),
            distance(cfg.BACK_RIGHT))

# ---------- Drive motors ----------
def _drive_pwm(pin):
    p = PWM(Pin(pin)); p.freq(cfg.DRIVE_PWM_HZ); p.duty_u16(0)
    return p

in1 = _drive_pwm(cfg.LEFT_IN1);  in2 = _drive_pwm(cfg.LEFT_IN2)
in3 = _drive_pwm(cfg.RIGHT_IN3); in4 = _drive_pwm(cfg.RIGHT_IN4)

def _duty(power):
    return int(max(0.0, min(1.0, power)) * 65535)

def left(d, power=1.0):
    d *= cfg.LEFT_DIR
    in1.duty_u16(_duty(power) if d > 0 else 0)
    in2.duty_u16(_duty(power) if d < 0 else 0)

def right(d, power=1.0):
    d *= cfg.RIGHT_DIR
    in3.duty_u16(_duty(power) if d > 0 else 0)
    in4.duty_u16(_duty(power) if d < 0 else 0)

def stop():
    left(0); right(0)

def forward():
    """Start both wheels forward (trimmed to drive straight) and leave them running."""
    left(1, cfg.LEFT_TRIM); right(1, cfg.RIGHT_TRIM)

def drive(left_power, right_power):
    """Both wheels forward at the given powers (0..1). Used by the gyro
    steering: the powers are already trimmed + corrected by navigation.py."""
    left(1, left_power); right(1, right_power)

def backward():
    left(-1, cfg.LEFT_TRIM); right(-1, cfg.RIGHT_TRIM)

def drive_back(left_power, right_power):
    """Both wheels backward at the given powers (gyro steering in reverse)."""
    left(-1, left_power); right(-1, right_power)

def spin_right(power=1.0):
    left(1, power); right(-1, power)

def spin_left(power=1.0):
    left(-1, power); right(1, power)

def pause():
    stop()
    time.sleep_ms(cfg.SWITCH_PAUSE_MS)

def safe_state():
    """Everything off and parked: wheels, flywheels, gate at 0."""
    stop()
    flywheels_off()
    gate_close()
    led.off()

def shutdown():
    safe_state()
    time.sleep_ms(500)
    gate.deinit()
    fw_ena.deinit()
    turret.deinit()
