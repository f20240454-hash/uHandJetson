# Robotic hand (Jetson Orin Nano + PCA9685)

A 5-finger robotic hand with a wrist servo, driven by a Jetson Orin Nano through a PCA9685 servo board. It can play preset poses or copy your hand live from a camera.

## Hardware

**PCA9685 → Jetson 40-pin header (I2C bus 7, address 0x40)**

| PCA9685 | Jetson pin |
|---|---|
| VCC | 1 (3.3 V) |
| GND | 6 |
| SDA | 3 |
| SCL | 5 |

**Servo power:** bench supply at 5.3 V with a 5 A limit, connected to the PCA9685 green terminal (V+ and GND). Never power the servos from the Jetson. Remember to press **Output** on the supply.

**Servo plugs:** one column per channel, with brown on GND, red on V+ and orange on PWM.

## Channel map and calibrated limits (µs)

| Ch | Joint | Open / Left | Closed / Right |
|---|---|---|---|
| 0 | Thumb | 2500 | 500 |
| 1 | Index | 1150 | 2300 |
| 2 | Middle | 1100 | 2450 |
| 3 | Ring | 800 | 2500 |
| 4 | Pinky | 1100 | 2300 |
| 5 | Wrist | 2600 (left) | 1400 (right) |

## Setup

cd ~ |
git clone https://github.com/f20240454-hash/uHandJetson.git |
cd uHandJetson |
source ~/mirror-env/bin/activate |
pip install -r requirements.txt |
sed -i 's/^from smbus import SMBus/from smbus2 import SMBus/' *.py |

## Scripts, in order of use

| Script | What it does |
|---|---|
| `1_test_one_servo.py` | Moves channel 0 to check the wiring |
| `2_find_channels.py` | Wiggles channels 0–15 one at a time to see which servo is where |
| `3_find_limits.py` | Type `channel pulse` (e.g. `2 1500`) to find each servo's safe range |
| `4_hand_controller.py` | Keyboard control: `open`, `fist`, `point`, `peace`, `thumbsup`, `pinch`, `rock`, `wave`, `count`, `<joint> <0-1>` |
| `5_camera_test.py` | Opens the camera and shows the live picture |
| `6_hand_mirror.py` | The robot hand copies your hand from the camera (wrist held fixed) |

The scripts open `/dev/i2c-7` directly. Scripts 1–4 use the system `python3-smbus` package and were written to run with `sudo python3`. Scripts 5–6 run inside the venv with plain `python`, which also works for 1–4 if your user is in the `i2c` group.

## Tuning `6_hand_mirror.py`

All settings are at the top of the file:

- `ROTATE`: camera rotation (`cv2.ROTATE_90_CLOCKWISE`, `cv2.ROTATE_90_COUNTERCLOCKWISE` or `None`)
- `MIN_CUTOFF`: lower is steadier when your hand is still
- `BETA`: higher reacts faster when your hand moves quickly
- `THUMB_MIN_CUTOFF`: extra smoothing for the thumb
- `DEADBAND`: the smallest change in µs that moves a servo
- `SNAP`: values near 0 or 1 snap to fully open or closed
- `MIN_HAND`: ignores hands smaller than this fraction of the frame
- `OPEN_RATIO` / `CLOSED_RATIO` / `THUMB_OPEN` / `THUMB_CLOSED`: how finger bend maps to 0–1

For best tracking, keep your hand 40–80 cm from the camera with your palm facing it, and keep other people's hands out of view.
