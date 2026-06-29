from machine import SPI, Pin, ADC 
import sdcard, uos
import time
import random

# Here we intialise our SPI peripheral, and then send it off to the library to use
spi = SPI(1,sck=Pin(14), mosi=Pin(15), miso=Pin(12))
cs = Pin(13)
sd = sdcard.SDCard(spi, cs)

# Here we mount the SD card so that our Pico can see it
uos.mount(sd, '/sd')
print(uos.listdir('/sd'))

print("Starting ADC samples")

# Open a text file on the sd card, then generate a number and write it to the file "adcData.txt"
with open('/sd/adcData.txt', "w") as f:
    while True:
        x = random.randint(0, 100)
        f.write(str(x)) # Write sample data
        f.write('\n') # A new line
        f.flush() # Force writing of buffered data to the SD card
        print(x)
        time.sleep_ms(500)