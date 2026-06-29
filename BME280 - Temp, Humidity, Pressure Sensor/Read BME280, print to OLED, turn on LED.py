from machine import Pin, I2C
from time import sleep
import BME280
import ssd1306

# Pico 2 I2C0 on GP8 (SDA) and GP9 (SCL)
i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=400000)

# Scan for I2C devices
print("I2C devices found:", [hex(x) for x in i2c.scan()])

# Set up OLED
oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3C)

#Set up LED
led = Pin(15, Pin.OUT)

# Set up BME280
bme = BME280.BME280(i2c=i2c)

while True:

    try:
        # Read raw values
        hum = bme.humidity
        pres = bme.pressure
        led.value() == 0

        # Read temperature in Fahrenheit
        temp_f = (bme.read_temperature() / 100) * (9 / 5) + 32

        #Tune on LED if temp is over 68.06
        if temp_f > 68.06:
            led.value(1)
        else:
            led.value(0)
            
            
        # Print to shell
        print("Temperature:", round(temp_f, 2), "F")
        print("Humidity:", hum)
        print("Pressure:", pres)
        print()

        # Print to OLED
        oled.fill(0)
        oled.text("Temp:", 0, 0)
        oled.text("{:.2f} F".format(temp_f), 0, 9)
        oled.text("Hum:", 0, 25)
        oled.text(str(hum), 0, 35)
        oled.text("Pres:", 0, 50)

        # Pressure may be too long, trim if needed
        oled.text(str(pres)[:10], 40, 50)

        # Update OLED
        oled.show()

    except OSError as e:
        print("Error:", e)

    sleep(.5)