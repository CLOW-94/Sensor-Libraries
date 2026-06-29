from machine import I2C, Pin, PWM
import time
import ssd1306
from HCSR04 import HCSR04

#set i2c bus
i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=400000)

#scan for I2C device
print("I2C devices found:", [hex(x) for x in i2c.scan()])

#Set up OLED
oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3c)

#set up HC-SR04 Ultrasonic sensor
#must have resistor between board and echo
#Need VBUS 5V 
sensor = HCSR04(trigger_pin=15, echo_pin=14, echo_timeout_us=30000) 


#set up PWM LED on pin 16, GND
pwm_pin = PWM(Pin(16))
# set the pin frequency (this is not duty cycle)
pwm_pin.freq(1000)

while True:

    try:
        # clear OLED
        oled.fill(0)

        # Measure distance in centimeters
        distance_cm = sensor.distance_cm()
        # Convert distance from centimeters to inches
        distance_inch = distance_cm * 0.393701
        # Convert distance from inches to feet
        distance_feet = distance_inch / 12

        # limit distance to 0-100 inches so PWM stays valid
        if distance_inch < 0:
            distance_inch = 0
        if distance_inch > 1000:
            distance_inch = 1000

        # close = dim, far = bright
        pwm_value = int((distance_inch / 1000) * 65535)

        # if you want close = bright, use this instead:
        # pwm_value = int(((100 - distance_inch) / 100) * 65535)

        # send PWM to LED
        pwm_pin.duty_u16(pwm_value)

        # print to shell
        print("Distance: {:.2f} in".format(distance_inch))
        print("PWM:", pwm_value)

        # print to OLED
        oled.text("Distance:", 0, 0)
        oled.text("{:.2f} in".format(distance_inch), 0, 12)
        oled.text("PWM:", 0, 30)
        oled.text(str(pwm_value), 0, 42)

        # update OLED
        oled.show()

    except OSError as e:
        print("Error:", e)

    time.sleep(0.1)
