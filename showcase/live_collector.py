import serial
import time
import winsound
from datetime import datetime as dtm
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# Setup
arduino_port = "COM6"  # Change as needed
baud = 115200
mesure_time = 60  # seconds

hex_str = hex(int(dtm.now().strftime("%m%d%H%M%S")))[2:].upper()
file_name = "data_" + hex_str + ".csv"

serp = serial.Serial(port=arduino_port, baudrate=baud, timeout=1)
print("Connected to Arduino port:", arduino_port)
start_time = time.monotonic()

# Rolling buffer for plotting
MAX_POINTS = 200
sensor_data = []

# Open CSV file
try:
    csv = open(file_name, "a+")
    print("Created or opened file:", file_name)
except IOError as e:
    print("Could not create file:", e)
    exit(1)

csv.write("top,midtop,midbot,bot\n")

# Plot setup
fig, ax = plt.subplots()
lines = []

def update_plot(frame):
    ax.clear()
    if not sensor_data:
        return
    num_channels = len(sensor_data[0])
    for i in range(num_channels):
        ax.plot([row[i] for row in sensor_data], label=f"Sensor {i+1}")
    ax.set_ylim(0, 50)  # Adjust to your sensor range
    ax.set_xlabel("Samples")
    ax.set_ylabel("Value")
    ax.set_title("Real-Time Sensor Data")
    ax.legend()

# Reading from serial
def read_serial():
    """Read available lines from serial and update buffer/CSV."""
    while serp.inWaiting() > 0:
        line = serp.readline().decode('utf-8').strip()
        if line:
            try:
                values = list(map(float, line.split(',')))
            except ValueError:
                # Skip malformed lines
                return
            sensor_data.append(values)
            if len(sensor_data) > MAX_POINTS:
                sensor_data.pop(0)
            csv.write(line + "\n")
            csv.flush()

# Plot animated signal
def animate(frame):
    read_serial()
    update_plot(frame)
    # Stop animation after measure_time
    if time.monotonic() - start_time >= mesure_time:
        ani.event_source.stop()
        csv.close()
        winsound.MessageBeep()
        print("Operation Completed.")
        plt.close(fig)

# Run animation
ani = FuncAnimation(fig, animate, interval=50)
plt.show()