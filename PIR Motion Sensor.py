from machine import Pin
import time

pir_pin = Pin(6, Pin.IN, Pin.PULL_DOWN)   # helps avoid floating
led_pin = Pin(7, Pin.OUT)

motion_detected = False

def pir_interrupt(pin):
    global motion_detected
    motion_detected = (pin.value() == 1)
    led_pin.value(1 if motion_detected else 0)

pir_pin.irq(trigger=(Pin.IRQ_RISING | Pin.IRQ_FALLING), handler=pir_interrupt)

print("Warming up PIR...")
time.sleep(5)
print("Ready.")

prev = None

try:
    while True:
        if motion_detected != prev:
            print("Motion detected!" if motion_detected else "Motion stopped")
            prev = motion_detected
        time.sleep(0.01)

except KeyboardInterrupt:
    pir_pin.irq(trigger=0)
    led_pin.value(0)
    print("Stopped.")