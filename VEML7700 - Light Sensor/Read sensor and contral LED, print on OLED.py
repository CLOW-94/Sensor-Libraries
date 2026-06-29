from machine import I2C, Pin, ADC, PWM
import time
from veml7700 import VEML7700
import ssd1306

#set i2c bus
i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=400000)

#scan for I2C device
print("I2C devices found:", [hex(x) for x in i2c.scan()])

sensor = VEML7700(i2c) #VEML7700 Light sensor
oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3c) #OLED 


#set up PWM LED on pin 16, GND
pwm_pin = PWM(Pin(16))
# set the pin frequency (this is not duty cycle)
pwm_pin.freq(100)

while True:
    oled.fill(0)
    #Read white light from sensor
    light = int(sensor.white())
    #Pins max to 100 and minimun to 0. Converts to percent. 540 is max reading is got at the time. Change as needed.
    white_percent = int(min(100, max(10, (light/ 540) * 100)))
    
    #pmw_value = int((white_percent / 100) * 65535) #Calculates PWM power. Inverse, Light is bright when white is high, light is dim when white is low
    pwm_value = int(((100 - white_percent) / 100) * 65535) #Calculates PWM power. Inverse, Light is dim when white is high, light is bright when white is low

    # send the reading as a PWM duty cycle to pin 16
    pwm_pin.duty_u16(pwm_value)
    
    #print white reading and white light percentage. LED will be powered by 100 - white_percent
    print("white: ", light, "percent: ", round(white_percent, 1), "led power", pwm_value)
    
    #print to OLED
    oled.text("White: {}".format(light), 0, 0)
    oled.text("Pct: {}%".format(white_percent), 0, 20) #using 20 instead of 10 to avoid half yellow, half blue
    oled.text("PWM: {}".format(pwm_value), 0, 30)
    # 49 is far right, 55 is the bottom of the screen
    
    #Push readings to OLED
    oled.show()
    time.sleep(0.05)
    
    
    





