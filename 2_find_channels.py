# 2_find_channels.py - wiggles channels 0-15 one at a time to find which servo is where
# Run: sudo python3 2_find_channels.py
from smbus import SMBus
import time

bus, addr = SMBus(7), 0x40
bus.write_byte_data(addr, 0x00, 0x10)
bus.write_byte_data(addr, 0xFE, 121)
bus.write_byte_data(addr, 0x00, 0x00)
time.sleep(0.005)
bus.write_byte_data(addr, 0x00, 0xA0)

def pulse(ch, us):
    t = int(us * 4096 / 20000)
    bus.write_i2c_block_data(addr, 0x06 + 4*ch, [0, 0, t & 0xFF, t >> 8])

for ch in range(16):
    input(f"Press Enter to wiggle channel {ch}...")
    for us in (1500, 1300, 1700, 1500):
        pulse(ch, us); time.sleep(0.6)
    pulse(ch, 0)
