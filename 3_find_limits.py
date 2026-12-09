# 3_find_limits.py - type a channel and pulse to move one servo (for finding limits)
# Run: sudo python3 3_find_limits.py
from smbus import SMBus
import time

bus, addr = SMBus(7), 0x40
bus.write_byte_data(addr, 0x00, 0x10)
bus.write_byte_data(addr, 0xFE, 121)
bus.write_byte_data(addr, 0x00, 0x00)
time.sleep(0.005)
bus.write_byte_data(addr, 0x00, 0xA0)

NAMES = {0: "thumb", 1: "index", 2: "middle", 3: "ring", 4: "pinky", 5: "wrist"}

def pulse(ch, us):
    t = int(us * 4096 / 20000)
    bus.write_i2c_block_data(addr, 0x06 + 4*ch, [0, 0, t & 0xFF, t >> 8])

print("Type: channel pulse   e.g.  2 1500   (pulse 0 = release, q = quit)")
while True:
    s = input("> ").strip()
    if s == "q":
        break
    try:
        ch, us = map(int, s.split())
        if us and not 500 <= us <= 2600:
            print("keep pulse between 500 and 2600"); continue
        pulse(ch, us)
        print(f"  {NAMES.get(ch, 'ch'+str(ch))} -> {us}")
    except ValueError:
        print("format: channel pulse")
for c in range(16):
    pulse(c, 0)
