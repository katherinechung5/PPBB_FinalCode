# DO 6000 or LOWER FOR POT !!!!!!!!!

# IR range tuning with the potentiometer (knob).
# Prints the IR reading and the knob's threshold 10 times a second.

from machine import Pin, ADC, PWM
import time


TURRET_DEG = 82
turret = PWM(Pin(15))
turret.freq(50)

def set_turret(deg):
    deg = max(0, min(180, deg))
    us = 500 + deg * 2000 / 180 
    turret.duty_ns(int(us) * 1000)

set_turret(TURRET_DEG)
time.sleep_ms(500) 

sensor = ADC(26)
pot = ADC(27)
status = Pin("LED", Pin.OUT)

def avg(adc, samples=30):
    return sum(adc.read_u16() for _ in range(samples)) / samples

try:
    while True:
        reading = avg(sensor)
        time.sleep_ms(5) 
        threshold = avg(pot)

        if reading > threshold:
            status.value(1)
            print("LIGHT DETECTED | reading:", int(reading), "| threshold:", int(threshold))
        else:
            status.value(0)
            print("No light       | reading:", int(reading), "| threshold:", int(threshold))

        time.sleep_ms(100)

except KeyboardInterrupt:
    status.value(0)
    turret.deinit()
    print("Stopped.")
