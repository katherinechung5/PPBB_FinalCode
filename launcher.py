# Launching mechanism:
# The gate opens. Then the robot jolts forward then backward so the ball rolls into the flywheels. 
# The gate stays open until the flywheels are switched off.

import time
import config as cfg
import hardware as hw
import navigation as nav

def fire():
    nav.pause()
    aim = nav.heading() 
    hw.flywheels_on() 
    time.sleep(cfg.SPINUP_S) 
    hw.gate_open()
    time.sleep(cfg.GATE_SETTLE_S)
    nav.drive_pulse(cfg.JOLT_FWD_MS, aim) 
    nav.stop() 
    nav.reverse_pulse(cfg.JOLT_BACK_MS, aim) 
    nav.stop()
    time.sleep(cfg.RECOIL_PAUSE_S)
    hw.gate_close()
    hw.flywheels_off()
