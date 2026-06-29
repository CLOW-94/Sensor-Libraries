import ssd1306
import time
from machine import Pin, I2C


# Initialize I2C object and OLED display object
i2c = I2C(0, scl=Pin(9), sda=Pin(8), freq=400000)
oled = ssd1306.SSD1306_I2C(128, 64, i2c, addr=0x3c)

# Clear OLED display
oled.fill(0)

# Display 'Hello World'
                        #(x,y) coordinates
oled.text("Hello, world!", 0, 0)

# Push changes to the display
oled.show()