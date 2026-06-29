#Code to use sensor
#https://randomnerdtutorials.com/raspberry-pi-pico-hc-sr04-micropython/

from machine import Pin
import time
from HCSR04 import HCSR04

# Initialize the HC-SR04 sensor with trigger on GPIO 27 and echo on GPIO 28
sensor = HCSR04(trigger_pin=15, echo_pin=14, echo_timeout_us=30000)
#buzzer = Pin(16, Pin.OUT)
led = Pin(7, Pin.OUT)


def flash_led(times=5, on=0.15, off=0.15):	#Flashes led on for .15sec, then off for .15sec
    for _ in range(times):
        led.value(1)
        time.sleep(on)
        led.value(0)
        time.sleep(off)
    led.value(0)  # ensure off

while True:
    try:
        # Measure distance in centimeters
        distance_cm = sensor.distance_cm()
        # Convert distance from centimeters to inches
        distance_inch = distance_cm * 0.393701
        # Convert distance from inches to feet
        distance_feet = distance_inch / 12
        print('Distance: {:.2f} ft'.format(distance_feet))
        
        # Measure distance in millimeters
        #distance_mm = sensor.distance_mm()
        #print('Distance: {} mm'.format(distance_mm))
       # if distance_mm > 1000: #sets off buzzer if distance is less than X mm
       #     buzzer.value(1)
       # else:
       #     buzzer.value(0)
        
       # if distance_mm > 1000: #turns on LED if distance is less than X mm
       #     flash_led(2) #(X) is number of flashes. Length set above
       #     time.sleep(.1) #when true, delays next reading by X seconds

            
       # else:
        #    led.value(0)

    except OSError as e:
        print('Error:', e)
    
    # Wait 1 second before the next measurement
    time.sleep(.1) 