# ---------- Ultrasonic sensors (trig, echo) ----------
US_PINS = {1: (0, 1), 2: (2, 3), 3: (4, 5), 4: (6, 7), 5: (8, 9), 6: (10, 11)}
FRONT_LEFT, FRONT_CENTER, FRONT_RIGHT = 6, 5, 4
BACK_LEFT,  BACK_CENTER,  BACK_RIGHT  = 1, 2, 3

# ---------- Drive motors (L298N #1) ----------
LEFT_IN1, LEFT_IN2   = 17, 18
RIGHT_IN3, RIGHT_IN4 = 19, 20
LEFT_DIR  = 1
RIGHT_DIR = -1

# Drive motor speed control
LEFT_TRIM  = 0.91
RIGHT_TRIM = 1.00
DRIVE_PWM_HZ = 50

# ---------- Flywheels (L298N #2, output A) ----------
FLY_ENA = 28
FLY_IN1 = 21
FLY_IN2 = 22
FLY_DIR = -1
                        
FLY_SPEED = 0.3 # flwheel speed ratio, 0 to 1

# ---------- Servos ----------
TURRET_PIN = 15 # IR photodiode. 0 = right, 90 = forward, 180 = left
GATE_PIN = 16
GATE_CLOSED = 0 # gate shut
GATE_OPEN = 55 # gate open

# ---------- IR detector ----------
IR_SENSOR_ADC = 26
IR_POT_ADC = 27
IR_SAMPLES = 20

# ---------- Obstacle avoidance ----------
CLOSE_CM = 17
SIDE_CLOSE_CM = 16
DRIVE_MS = 60 
BACKUP_MS = 400
SWITCH_PAUSE_MS = 150
EVADE_MAX_DEG = 60 
EVADE_MARGIN_DEG = 10
BACKOUT_DEG = 60
EVADE_SPIN_POWER = 0.7
TRAIL_CLOSE_CM = 10 
EVADE_MAX_OFF_GOAL_DEG = 90  

# ---------- Heading / dead reckoning ----------
TURN_RATE_DPS = 235 # degrees per second of in-place pivot
MIN_PIVOT_MS = 25
PIVOT_STARTUP_MS = 20 # extra ms added to every turn for motor start-up.

# ---------- IMU (MPU-6050 gyro) ----------
USE_IMU = True
IMU_I2C_ID = 0
IMU_SDA = 12
IMU_SCL = 13
IMU_ADDR = 0x68
IMU_SIGN = 1
IMU_SIGN_CHECK = True 
IMU_TURN_EARLY_DEG = 5
IMU_SETTLE_MS = 200
IMU_SLOW_ZONE_DEG = 30  
IMU_SLOW_POWER = 0.6
IMU_TURN_TOL_DEG = 4
IMU_TURN_FIXES = 3 
HOLD_DEADBAND_DEG = 1.0 
HOLD_KP = 0.03 
HOLD_MAX_CORR = 0.3 
PASS_CLEAR_CM = 35 
LOG_TO_FILE = True # write log to log.txt on Pico

ALIGN_TOL_DEG = 12 # heading error max
NUDGE_DEG = 20 # biggest single course correction

# ---------- Staying on the dock-to-base line ----------
DRIVE_SPEED_CMS = 31.5 # cm per second driving forward
LINE_LOOKAHEAD_CM = 60
LINE_MAX_DEG = 60
EVADE_COMMIT_STEPS = 8

# ---------- Shooting ----------
SPINUP_S = 0.25 
GATE_SETTLE_S = 0.25
JOLT_FWD_MS = 500 
JOLT_BACK_MS = 1000 
RECOIL_PAUSE_S = 1.0

# ---------- IR turret: always scanning while traversing ----------
TURRET_FORWARD_DEG = 82 # turret angle that points straight ahead
TURRET_ZERO_IS_RIGHT = True
TURRET_MIN_DEG = 0
TURRET_MAX_DEG = 180
TURRET_SWEEP_DPS = 120 # scan speed
TURRET_TICK_MS = 20
TURRET_SETTLE_MS = 150
IR_DETECT_HITS = 3 # 3 IR readings in a row = "detected"
IR_MARGIN = 0
IR_POT_REFRESH_MS = 300 

# ---------- Which IR is the right one ----------
TARGET_SECTOR_DEG = 80

# ---------- Scans after the IR is detected ----------
LOCAL_SCAN_DEG = 30 # re-aim scan when the IR drops out mid-approach
LOCAL_SCAN_STEP = 5 
SCAN_SETTLE_MS = 40 
IGNORE_AFTER_FAIL_MS = 2500 

# ---------- Driving at the IR ----------
APPROACH_STOP_CM = 30
HOME_STOP_CM = 25
HOME_MID_ALIGN_CM = 60 
RANGE_TOL_CM = 5 
REAR_MIN_CM = 5 
BACKUP_MAX_MS = 3000
APPROACH_POWER = 0.7
APPROACH_MISSES = 3 
APPROACH_MAX_REAIMS = 6
APPROACH_TIMEOUT_S = 20 
WALL_CHECK = False 
WALL_SIDE_RATIO = 2.5 
WALL_SIDE_SLACK_CM = 20

# ---------- Quick alignment (after detection, and right before the shot) ----------
ALIGN_WINDOW_DEG = 5 
ALIGN_STEP_DEG = 2.5
ALIGN_WIDE_DEG = 20 
AIM_TOL_DEG = 3 
SHOOT_OFFSET_DEG = 0

# ---------- Cycle ----------
START_DELAY_S = 3
HOME_WAIT_S = 1
