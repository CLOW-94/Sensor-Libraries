from machine import Pin, I2C
from time import sleep
import BMP280

#ESP32 
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=100000)
# Pico / Pico 2
#i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=100000)

print("I2C devices:", [hex(addr) for addr in i2c.scan()])

# Change address to 0x77 if your scan shows 0x77 instead of 0x76
bmp = BMP280.BMP280(i2c=i2c, address=0x76)

while True:
    temp_c = bmp.temperature
    pressure = bmp.pressure

    # Fahrenheit
    temp_f = (bmp.read_temperature() / 100) * (9 / 5) + 32
    temp_f = str(round(temp_f, 2)) + "F"

    print("Temperature:", temp_c, "/", temp_f)
    print("Pressure:", pressure)
    print("-----")

    sleep(1)
