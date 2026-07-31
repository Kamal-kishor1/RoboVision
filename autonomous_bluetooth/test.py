import serial
import time

bt = serial.Serial('COM5', 9600, timeout=1)
time.sleep(2)

bt.write(b'F')   # Forward
bt.write(b'S')   # Stop
