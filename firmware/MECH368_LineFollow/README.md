# MECH 368: standalone line follower (car only, no remote)

Sketch: `MECH368_LineFollow/MECH368_LineFollow.ino`. Upload it to the car board only. It needs just the **Arduino_APDS9960** library (no BLE). Pins and geometry are the bench-verified ones: left = 5/6 + encoder D4/D7, right = 9/10 + D2/D3, 44 mm wheels, 80 mm track. IR: A0 left, A1 middle, A2 right.

Steering is analog now (weighted position, like the reference line.cpp). Not compiled with the Arduino toolchain here (downloads are blocked in this sandbox). It passes a host C++ syntax check, and a host simulation drove it around a test track with 6 mixed left/right 90-degree corners (sensors 45 to 100 mm ahead of the axle): all corners taken, stops at the end of the line.

## Running it
1. Put the car on the line, sensors over the black.
2. Power on (battery). The RGB blinks green for 3 s, then it drives (green).
3. It will not start until the middle sensor sees black (RGB blinks yellow until then).
4. **Stop / start:** swipe a hand over the board, or send `a` / `s` on USB serial.

| Car RGB | Meaning |
|---|---|
| slow blue blink | stopped, idle |
| yellow blink | waiting: middle sensor not on black |
| green blink | countdown |
| green | following |
| cyan | turning at a corner |
| magenta blink | line not found, stopped |
| red blink | wheel fault (stalled / wrong direction), stopped |

## 90-degree corners
When all three sensors are on white for 40 ms, the line has ended at a corner. The car pivots in place and stops as soon as any sensor sees black, then follows again.
Which way it pivots first, in this order:
1. `CORNER_PLAN`, if you fill it in (e.g. `"LRRL"`, the corners in driving order). **Recommended for the demo** if you know the track: every corner goes the right way first.
2. The outer sensor that saw black last (helps when the car reaches the corner at a slight angle).
3. The side the line drifted to in the last 0.8 s.
4. `CORNER_DEFAULT_DIR` (left).

A square corner met straight on usually gives no clue, so the first guess is often a coin flip. A wrong guess costs about one extra second: it pivots 90 degrees, finds nothing, then sweeps back past the start and finds the line on the other side. If nothing is found within 100 degrees the other way, it stops (magenta).

**Mounting:** keep the sensor row at least ~45 mm in front of the wheel axle. In simulation, with sensors only 30 mm ahead, the car sometimes turned back down the line it came from after a wrong first guess.

## Type in your sensor readings (USB, Serial Monitor 115200)
In section 3 of the sketch:
```
//                       LEFT(A0) MIDDLE(A1) RIGHT(A2)
int IR_WHITE[3]       = { 1000,    1000,      1000 };   // reading on white
int IR_BLACK[3]       = { 3500,    3500,      3500 };   // reading on the black line
```
1. Set `START_ON_POWER_UP = false`, upload, send `i`.
2. Hold the car so all three sensors are over plain white: write the three raw numbers into `IR_WHITE`.
3. Hold a sensor over the middle of the black line (slide the car sideways so each one gets a turn): write its number into `IR_BLACK`.
4. Upload again.

Each sensor is scaled to a darkness 0 (white) .. 1 (black) with its own two numbers. The steering uses a weighted average of the three darkness values, `pos`, from -1 (line under the left sensor) through 0 (centred) to +1 (under the right sensor). A sensor sitting on the line edge reads about half dark and gives a smooth, proportional signal instead of flipping between black and white.

### The `i` debug line (10 times a second)
```
raw 3480,3510,2300 | dark 0.99,1.00,0.52 BBw | pos -0.25 | v 0.10 w 0.88 (LEFT) | rpm L,R 27,59 | FOLLOW
```
- `raw` and `dark` per sensor L,M,R; `B`/`w` = counts as on the line or not.
- `pos` < 0 means the line is to the left, so `w` > 0 and it says (LEFT): right wheel faster.
- On a straight line, with the car centred by hand, `pos` should be near 0. If it isn't, one sensor's white/black numbers are off, or the sensors sit off-centre: fix the numbers, or set `LINE_CENTER_TRIM` to minus the `pos` you see.

### Checks if it still turns one way
- **Sensor order:** cover only the physically LEFT sensor with black: the FIRST number in `raw` must change. If the third one changes, A0 and A2 are swapped (swap the pins in `IR_PIN`).
- **Steering direction:** wheels lifted, run with `a`, and slide the line to the car's left: `pos` goes negative, it says (LEFT), and the RIGHT wheel turns faster.

## Test procedure
1. Wheels lifted, USB, `START_ON_POWER_UP = false`. Send `i`: check each sensor reads high on black, low on white.
2. Type `IR_WHITE` / `IR_BLACK` from the `i` readings, re-upload. Centred on the line, `pos` should read about 0.
3. Still lifted, hold a strip of the line under the sensors, send `a`. After 1 s both wheels forward. Slide the strip so the right sensor sees white: the right wheel speeds up (turn left). Opposite for the left. Pull the strip away: wheels spin opposite ways (corner search), then stop after about 2 s. Send `s`.
4. Floor, straight line. Then one left and one right corner. Then the full track.
5. Set `START_ON_POWER_UP = true` for battery runs.

## Tuning knobs (sections 1, 3, 4)
| Knob | Default | Change when |
|---|---|---|
| `LINE_V` | 0.12 m/s | Raise in 0.02 steps once it follows cleanly |
| `LINE_KP` | 3.5 | Drifts off: raise. Wobbles on straights: lower |
| `LINE_KD` | 0.15 | Wobble KP can't fix: raise a little |
| `LINE_SLOWDOWN` | 0.6 | Overshoots: raise toward 0.8 |
| `CORNER_PLAN` | "" | Fill in the track's corners, e.g. "LRRL" |
| `CORNER_DEFAULT_DIR` | +1 (left) | Most corners go right: set -1 |
| `CORNER_W` | 3.0 rad/s | Pivots past the line before seeing it: lower |
| `CORNER_FIRST_DEG` / `CORNER_SECOND_DEG` | 90 / 100 | Corner found late: raise a bit |
| `LOST_CONFIRM_MS` | 40 | Starts a corner turn on gaps or noise: raise |
| `IR_WHITE` / `IR_BLACK` | 1000 / 3500 | Your readings on white and on the line |
| `LINE_CENTER_TRIM` | 0 | Drifts to one side on straights: set to minus the `pos` you see when centred |
| `START_DELAY_MS` | 3000 | Countdown after power-up |
