import os
import time
from machine import Pin, I2C
import BME280

# I2C setup
i2c = I2C(0, scl=Pin(22), sda=Pin(21), freq=400000)

# Scan for I2C devices
print("I2C devices found:", [hex(x) for x in i2c.scan()])

# Set up BME280
bme = BME280.BME280(i2c=i2c)

filename = "log.csv"

# Make file once with header
if filename not in os.listdir():
    with open(filename, "w") as f:
        f.write("date,time,temp_f\n")

while True:
    # Read temperature in Fahrenheit
    temp_f = (bme.read_temperature() / 100) * (9 / 5) + 32

    # Get current local time
    now = time.localtime()

    # Format date and time
    date_str = "{:04d}-{:02d}-{:02d}".format(now[0], now[1], now[2])
    time_str = "{:02d}:{:02d}:{:02d}".format(now[3], now[4], now[5])

    # Add F after reading
    temp_str = "{:.2f}".format(temp_f)

    # Append one line to the CSV
    with open(filename, "a") as f:
        f.write("{},{},{}\n".format(date_str, time_str, temp_str))

    # Keep serial output simple
    print("Logged:", date_str, time_str, temp_str)

    # Log every 10 seconds
    time.sleep(10)