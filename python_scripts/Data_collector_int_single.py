import serial
import time
import winsound
from datetime import datetime as dtm

# Defining the Arduino port
arduino_port = "COM6" #NEEDS CHANGES PROBABLY

# Baud rate
baud = 115200

# Path + filename for the .csv file
file_name = "lex\\" + "data_" + dtm.now().strftime("%m-%d_%H-%M-%S") + ".csv"

serp = serial.Serial(port = arduino_port, baudrate = baud, timeout = 1) #serial port connection
print("Connected to Arduino port: " + arduino_port)

try:
    with open(file_name, "a+") as csv:
        print("Created or opened file:", file_name)
except IOError as e:
    print("Could not create file:")
    print(e)

csv.close()

start_time = time.monotonic()
mesure_time = 1200
print("start:", dtm.now().strftime("%H:%M:%S"))
print(f"Mesuring time:{mesure_time/60}min")

sensor_data = ""

data_size = 5 # bytes

while time.monotonic() - start_time < mesure_time:
    if (serp.inWaiting() > 0):
        buffer_size = serp.inWaiting()
        while (buffer_size > 0):
            sensor_data += serp.read(data_size).decode('utf-8')
            buffer_size -= data_size

with open(file_name, 'w', encoding='UTF8') as f:
    f.write("top, topMid, botMid, bot\n")
    f.write(sensor_data.replace(",", "\n"))

winsound.MessageBeep()
input("Operaion Completed...")


