import serial
import time
import winsound
from datetime import datetime as dtm

# Defining the Arduino port
arduino_port = "COM6" #NEEDS CHANGES PROBABLY

# Baud rate
baud = 115200

serp = serial.Serial(port = arduino_port, baudrate = baud, timeout = 1) #serial port connection
print("Connected to Arduino port: " + arduino_port)


start_time = time.monotonic()
mesure_time = 60
print("start:", dtm.now().strftime("%H:%M:%S"))
print(f"Mesuring time:{mesure_time/60}min")

sensor_data = ""

data_size = 5 # bytes
elapsed_time = 0


while elapsed_time < mesure_time:
    elapsed_time = time.monotonic() - start_time
    if (serp.inWaiting() > 0):
        buffer_size = serp.inWaiting()
        while (buffer_size > 0):
            sensor_data += serp.read(data_size).decode('utf-8')
            buffer_size -= data_size

# File name for the .csv file
file_name ="data_" + dtm.now().strftime("%d_%H%M%S") + ".csv"

with open(file_name, 'w+', encoding='UTF8') as f:
    f.write("top, topMid, botMid, bot\n")
    f.write(sensor_data.replace(",", "\n"))

winsound.MessageBeep()
input("Operaion Completed...")


