from machine import Pin, I2C
from time import sleep
from veml7700 import VEML7700

# Example for ESP32
i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=100000)

print("I2C devices found:", [hex(x) for x in i2c.scan()])

sensor = VEML7700(i2c)

while True:
#     print("ALS raw:", sensor.read_als_raw())
#     print("White raw:", sensor.read_white_raw())
    print("Lux: {:.2f}".format(sensor.lux()))
    print("White level: {:.2f}".format(sensor.white()))
    print("-------------------")
    sleep(1)
    