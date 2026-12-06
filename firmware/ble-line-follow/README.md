# MECH 368: line following (car + remote update, 2026-12-06)

Built on the bench-fixed car sketch (left = pins 5/6 + encoder D4/D7, right = 9/10 + D2/D3, wheel 44 mm, track 80 mm). Upload **both** sketches: the remote now sends a 7th byte (line-mode toggle). The new car still accepts the old remote, but the old car rejects the new remote.

Not compiled with the Arduino toolchain here (Arduino downloads are blocked in this sandbox). It passes a host C++ syntax check, and a host simulation of the line logic (centered, drift left/right, line lost, search, found, give up, E-stop) behaves as intended.

## How it steers
- Sensors A0 = left, A1 = middle, A2 = right. Each reading is scaled 0 (white) to 1 (black) using the calibration.
- The 4 cm array sits inside the 5 cm line, so centered = all three black.
- Error `e = (whiteR - whiteL) * (1 + whiteM)`, range -2..+2. Right sensor on white means the car drifted right, so it turns left. If the middle goes white too, the correction doubles.
- `w = LINE_KP*e + LINE_KD*de/dt`, speed drops as |e| grows. This goes through the same [v, w] -> wheel RPM -> PI control as the remote.
- **Line lost** (all three white for 100 ms, e.g. a 90-degree corner or running off a curve): the car spins in place toward the side it last saw the line on, up to 120 degrees (measured with the encoders), then sweeps 120 degrees the other way. Any sensor on black = found, following resumes. Not found = car stops (RGB magenta blink).
- At a sharp 90-degree corner all three sensors leave the line at once, so there is no side to remember. It then tries `SEARCH_DEFAULT_DIR` first (left).

## Start / stop line mode
| How | Start | Stop |
|---|---|---|
| Remote button D3 to GND (new, optional) | press | press |
| Remote serial | `a` | `a` |
| Car serial | `a` | `a` or `s` |
| Swipe over the car's sensor | 2 swipes within 2 s | 1 swipe |

- With the remote connected, line mode only starts when the remote is armed (green, held level once). The car blinks cyan for 1 s, then goes.
- **Tilt the remote** while following = manual override (car RGB green). Level it for 0.4 s and line following resumes. The car prints a count of overrides (the spec scores "number of human remote operations").
- **Safety unchanged**: E-stop, 500 ms failsafe, BLE disconnect and wheel faults all stop the motors **and** turn line mode off. You restart it by hand.
- With no remote connected you can still start line mode from car serial (bench test). Then only `s`, `e` or a swipe stops it.

## Calibrate (do this first, on the real track surface)
- `k`: 5 s window. Slide the car slowly sideways across the line by hand so every sensor passes over white and black a few times.
- `u`: the car spins one full turn in place with the sensors over the line (wheels on the floor, remote armed).
- Either prints two lines, e.g. `int irWhite[3] = { 900, 950, 1010 };`. Paste them over the defaults in section 6b so they survive a reset. A sensor whose black-white span is under 300 counts is rejected and keeps its old values.
- `i` streams raw values, normalized values, B/w per sensor, error and state at 5 Hz.

## Car LED
| RGB | Meaning |
|---|---|
| white blink | calibrating |
| cyan blink (slow) | line mode starting in 1 s |
| cyan | following the line |
| cyan blink (fast) | line lost, searching |
| magenta blink | line not found, stopped |
| green (in line mode) | manual override from the remote |

The remote's RGB shows cyan / cyan blink for line mode / line lost.

## Test procedure
1. Upload both sketches. Car on USB, Serial Monitor 115200, remote **off**.
2. **Sensors**: send `i`. Hold the car over white, then over the line: each sensor's raw value should jump (black higher). Send `i` again to stop.
3. **Calibrate**: send `k`, slide the car across the line for 5 s. Paste the printed lines into the sketch and re-upload (or just keep going for this session).
4. **Wheels lifted** (car on a box, sensors over a strip of line held under it): send `a`. After 1 s both wheels turn forward at the same speed. Slide the paper so the right sensor sees white: the right wheel speeds up and the left slows (turn left). Opposite for the left sensor. Remove the line completely: after 0.1 s the wheels spin opposite ways (search), then stop after about 3 s. Send `s`.
5. **Remote**: turn it on, hold it level (green). Press D3 (or send `a` on the remote's serial): car RGB cyan. Tilt the remote: override (green). Level: back to cyan. Cover the remote's sensor: E-stop, line mode off.
6. **Floor, straight line, low speed**: put the car centered on the line, arm the remote, start line mode. Keep a thumb near the E-stop.
7. Then curves, then 90-degree corners.

## Tuning knobs (car sketch, section 6b)
| Knob | Default | Change when |
|---|---|---|
| `LINE_V` | 0.12 m/s | Start here; raise in 0.02 steps once it follows cleanly |
| `LINE_KP` | 1.8 | Drifts off curves: raise. Wobbles side to side on straights: lower |
| `LINE_KD` | 0.08 | Wobble that KP can't fix: raise a little (0.1-0.2) |
| `LINE_SLOWDOWN` | 0.6 | Overshoots curves: raise toward 0.8 |
| `LINE_MAX_W` | 4.0 rad/s | Turns too timid on tight curves: raise |
| `SEARCH_DEFAULT_DIR` | +1 (left) | Set to the direction most corners on the demo track turn |
| `SEARCH_ANGLE_DEG` | 120 | Corner found too late / searches too far |
| `LOST_CONFIRM_MS` | 100 | Starts searching on small gaps or noise: raise |
| `IR_ON_BLACK` / `IR_ON_WHITE` | 0.60 / 0.40 | Flickers between black and white at the edge: widen the gap |
| `SEARCH_W`, `CAL_SPIN_W` | 2.5 / 2.0 rad/s | Spins too fast to catch the line: lower |

## Not done yet
Obstacle sensors and avoidance, pose tracking (gyro + odometry), temperature logging. Battery monitor is still off until the divider is wired.
