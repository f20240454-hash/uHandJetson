# 6_hand_mirror.py - robot hand copies your hand from the camera
# Run: python 6_hand_mirror.py   (press q in the window to quit)
import time, math, statistics
from collections import deque
import cv2
import mediapipe as mp
from smbus2 import SMBus

CAM = 0
SHOW_NUMBERS = True

# ---- camera rotation ----
# if the picture is upside down, change to cv2.ROTATE_90_COUNTERCLOCKWISE
ROTATE = cv2.ROTATE_90_CLOCKWISE

# ---- smoothness settings ----
MIN_CUTOFF = 0.8      # lower = steadier when your hand is still
BETA = 1.5            # higher = reacts faster when your hand moves quickly
THUMB_MIN_CUTOFF = 0.4
MEDIAN_N = 7          # frames for spike removal
DEADBAND = 40         # servo only moves if target changes by more than this (us)
SNAP = 0.12           # values this close to 0 or 1 snap to fully open / closed
MIN_HAND = 0.12       # ignore hands smaller than this (fraction of frame)
WRIST_HOLD = 2000     # fixed wrist position (us)

ADDR = 0x40
bus = SMBus(7)
bus.write_byte_data(ADDR, 0x00, 0x10)
bus.write_byte_data(ADDR, 0xFE, 121)
bus.write_byte_data(ADDR, 0x00, 0x00)
time.sleep(0.005)
bus.write_byte_data(ADDR, 0x00, 0xA0)

def pulse(ch, us):
    t = int(us * 4096 / 20000)
    bus.write_i2c_block_data(ADDR, 0x06 + 4*ch, [0, 0, t & 0xFF, t >> 8])

JOINTS = {
    "thumb":  (0, 2500, 500),
    "index":  (1, 1150, 2300),
    "middle": (2, 1100, 2450),
    "ring":   (3, 800, 2500),
    "pinky":  (4, 1100, 2300),
}
WRIST_CH = 5

def to_us(name, f):
    _, a, b = JOINTS[name]
    f = max(0.0, min(1.0, f))
    return a + (b - a) * f

FINGERS = {"index": (5, 8), "middle": (9, 12), "ring": (13, 16), "pinky": (17, 20)}
OPEN_RATIO, CLOSED_RATIO = 1.9, 1.1
THUMB_OPEN, THUMB_CLOSED = 1.3, 0.6

def d(a, b):
    return math.hypot(a.x - b.x, a.y - b.y)

def curls(lm):
    out = {}
    for name, (mcp, tip) in FINGERS.items():
        r = d(lm[tip], lm[0]) / max(d(lm[mcp], lm[0]), 1e-6)
        out[name] = (OPEN_RATIO - r) / (OPEN_RATIO - CLOSED_RATIO)
    palm = max(d(lm[0], lm[9]), 1e-6)
    t = d(lm[4], lm[17]) / palm
    out["thumb"] = (THUMB_OPEN - t) / (THUMB_OPEN - THUMB_CLOSED)
    return {k: max(0.0, min(1.0, v)) for k, v in out.items()}

def hand_size(hl):
    ys = [p.y for p in hl.landmark]
    xs = [p.x for p in hl.landmark]
    return max(max(ys) - min(ys), max(xs) - min(xs))

class OneEuro:
    """Smooths a lot when still, little when moving fast."""
    def __init__(self, min_cutoff, beta, d_cutoff=1.0):
        self.mc, self.beta, self.dc = min_cutoff, beta, d_cutoff
        self.x = self.dx = self.t = None
    @staticmethod
    def _a(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)
    def __call__(self, x, t):
        if self.t is None:
            self.x, self.dx, self.t = x, 0.0, t
            return x
        dt = max(t - self.t, 1e-3)
        dx = (x - self.x) / dt
        ad = self._a(self.dc, dt)
        self.dx = ad * dx + (1 - ad) * self.dx
        a = self._a(self.mc + self.beta * abs(self.dx), dt)
        self.x = a * x + (1 - a) * self.x
        self.t = t
        return self.x

filters = {k: OneEuro(THUMB_MIN_CUTOFF if k == "thumb" else MIN_CUTOFF, BETA) for k in JOINTS}
history = {k: deque(maxlen=MEDIAN_N) for k in JOINTS}
value = {k: 0.0 for k in JOINTS}
last_us = {}

# start: hand open, wrist fixed
for name, (ch, a, b) in JOINTS.items():
    last_us[name] = to_us(name, 0)
    pulse(ch, last_us[name])
pulse(WRIST_CH, WRIST_HOLD)

cap = cv2.VideoCapture(CAM, cv2.CAP_V4L2)
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
if not cap.isOpened():
    raise SystemExit(f"Camera {CAM} didn't open. Run: ls /dev/video*")

hands = mp.solutions.hands.Hands(max_num_hands=2, model_complexity=1,
                                 min_detection_confidence=0.7,
                                 min_tracking_confidence=0.7)
draw = mp.solutions.drawing_utils
print("Show your hand to the camera. Press q in the window to quit.")

try:
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if ROTATE is not None:
            frame = cv2.rotate(frame, ROTATE)
        frame = cv2.flip(frame, 1)
        res = hands.process(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB))
        status = "no hand"
        if res.multi_hand_landmarks:
            hl = max(res.multi_hand_landmarks, key=hand_size)   # nearest hand
            if hand_size(hl) < MIN_HAND:
                status = "hand too far - come closer"
            else:
                status = "tracking"
                draw.draw_landmarks(frame, hl, mp.solutions.hands.HAND_CONNECTIONS)
                c = curls(hl.landmark)
                now = time.monotonic()
                for name in JOINTS:
                    history[name].append(c[name])
                    v = filters[name](statistics.median(history[name]), now)
                    if v < SNAP:
                        v = 0.0
                    elif v > 1 - SNAP:
                        v = 1.0
                    value[name] = v
                    us = to_us(name, v)
                    if abs(us - last_us[name]) > DEADBAND or v in (0.0, 1.0) and us != last_us[name]:
                        pulse(JOINTS[name][0], us)
                        last_us[name] = us
                if SHOW_NUMBERS:
                    print("  ".join(f"{k}:{v:.2f}" for k, v in value.items()), end="\r")
        cv2.putText(frame, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (0, 255, 0) if status == "tracking" else (0, 0, 255), 2)
        cv2.imshow("hand mirror", frame)
        if cv2.waitKey(1) & 0xFF == ord("q"):
            break
finally:
    for name, (ch, a, b) in JOINTS.items():
        pulse(ch, to_us(name, 0))
    time.sleep(0.5)
    for ch in range(6):
        pulse(ch, 0)
    cap.release()
    cv2.destroyAllWindows()
