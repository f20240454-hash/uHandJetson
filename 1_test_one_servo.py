# 1_test_one_servo.py - moves one servo (channel 0) to check wiring
# Run: sudo python3 1_test_one_servo.py
from smbus import SMBus
import time

bus, addr = SMBus(7), 0x40

# Set the PCA9685 to 50 Hz for servos
bus.write_byte_data(addr, 0x00, 0x10)   # sleep
bus.write_byte_data(addr, 0xFE, 121)    # prescale for 50 Hz
bus.write_byte_data(addr, 0x00, 0x00)   # wake
time.sleep(0.005)
bus.write_byte_data(addr, 0x00, 0xA0)   # restart + auto-increment

def pulse(ch, us):
    ticks = int(us * 4096 / 20000)
    bus.write_i2c_block_data(addr, 0x06 + 4*ch, [0, 0, ticks & 0xFF, ticks >> 8])

ch = 0
for us in (1500, 1200, 1800, 1500):   # centre, one side, other side, centre
    print(ch, us); pulse(ch, us); time.sleep(1)
pulse(ch, 0)  # release the servo
