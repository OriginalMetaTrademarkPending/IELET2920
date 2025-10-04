import serial
import time
from datetime import datetime as dtm


# Defining the Arduino port
arduino_port = "COM6"

# Baud rate
baud = 115200

# File name for the .csv file
file_name = "data_" + dtm.now() + ".cvs"

serp = serial.Serial(port = arduino_port, baudrate = baud, timeout = 1)
print("Connected to Arduino port: " + arduino_port)

try:
    with open(file_name, "a+") as csv:
        print("Created or opened file:", file_name)
except IOError as e:
    print("Could not create file:")
    print(e)

csv.close()

start_time = time.monotonic()
mesure_time = 10 #seconds

sensor_data = ""

data_size = 5*4 # bytes * n. of sensors

while time.monotonic() - start_time < mesure_time:
    if (serp.inWaiting() > 0):
        buffer_size = serp.inWaiting()
        while (buffer_size > 0):
            sensor_data += serp.read(data_size-1).decode('utf-8') + ";"
            serp.read(1);
            buffer_size -= data_size

with open(file_name, 'w', encoding='UTF8') as f:
    f.write("top, topMid, botMid, bot\n")
    f.write(sensor_data.replace(";", "\n"))



