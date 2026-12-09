# 4_hand_controller.py - robotic hand controller with poses and gestures
# Run: sudo python3 4_hand_controller.py
from smbus import SMBus
import time

ADDR = 0x40
bus = SMBus(7)

def init():
    bus.write_byte_data(ADDR, 0x00, 0x10)
    bus.write_byte_data(ADDR, 0xFE, 121)
    bus.write_byte_data(ADDR, 0x00, 0x00)
    time.sleep(0.005)
    bus.write_byte_data(ADDR, 0x00, 0xA0)

def pulse(ch, us):
    t = int(us * 4096 / 20000)
    bus.write_i2c_block_data(ADDR, 0x06 + 4*ch, [0, 0, t & 0xFF, t >> 8])

# name: (channel, open/left us, closed/right us)
JOINTS = {
    "thumb":  (0, 2500, 500),
    "index":  (1, 1150, 2300),
    "middle": (2, 1100, 2450),
    "ring":   (3, 800, 2500),
    "pinky":  (4, 1100, 2300),
    "wrist":  (5, 2600, 1400),
}

# 0 = open (wrist: left), 1 = closed (wrist: right)
POSES = {
    "open":     dict(thumb=0, index=0, middle=0, ring=0, pinky=0),
    "fist":     dict(thumb=1, index=1, middle=1, ring=1, pinky=1),
    "point":    dict(thumb=1, index=0, middle=1, ring=1, pinky=1),
    "peace":    dict(thumb=1, index=0, middle=0, ring=1, pinky=1),
    "thumbsup": dict(thumb=0, index=1, middle=1, ring=1, pinky=1),
    "pinch":    dict(thumb=0.6, index=0.6, middle=0, ring=0, pinky=0),
    "rock":     dict(thumb=1, index=0, middle=1, ring=1, pinky=0),
}

state = {n: 0.0 for n in JOINTS}
state["wrist"] = 0.5

def us_for(name, f):
    _, a, b = JOINTS[name]
    f = max(0.0, min(1.0, f))
    return a + (b - a) * f

def apply():
    for n, f in state.items():
        pulse(JOINTS[n][0], us_for(n, f))

def move(target, secs=0.6, steps=30):
    start = dict(state)
    for i in range(1, steps + 1):
        k = i / steps
        for n, f in target.items():
            state[n] = start[n] + (f - start[n]) * k
        apply()
        time.sleep(secs / steps)

def release():
    for n in JOINTS:
        pulse(JOINTS[n][0], 0)

def wave():
    move(POSES["open"])
    for _ in range(3):
        move({"wrist": 0.2}, 0.4)
        move({"wrist": 0.8}, 0.4)
    move({"wrist": 0.5}, 0.4)

def count():
    move(POSES["fist"])
    for n in ["index", "middle", "ring", "pinky", "thumb"]:
        move({n: 0}, 0.4)
        time.sleep(0.3)

init()
apply()
print("Poses:", ", ".join(POSES))
print("Also: <joint> <0-1>  e.g. 'index 0.5' / 'wrist 0.2', wave, count, off, q")
try:
    while True:
        cmd = input("> ").strip().lower().split()
        if not cmd:
            continue
        if cmd[0] == "q":
            break
        elif cmd[0] in POSES:
            move(POSES[cmd[0]])
        elif cmd[0] in JOINTS and len(cmd) == 2:
            try:
                move({cmd[0]: float(cmd[1])})
            except ValueError:
                print("value must be a number 0-1")
        elif cmd[0] == "wave":
            wave()
        elif cmd[0] == "count":
            count()
        elif cmd[0] == "off":
            release()
        else:
            print("unknown command")
finally:
    move(POSES["open"])
    release()
