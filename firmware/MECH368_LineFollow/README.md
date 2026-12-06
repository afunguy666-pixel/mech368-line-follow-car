# MECH 368 three-sensor line follower

Open [MECH368_LineFollow.ino](MECH368_LineFollow.ino) in Arduino IDE. Install Arduino Mbed OS Nano Boards, select **Arduino Nano 33 BLE**, and install **Arduino_APDS9960**. The sketch is self-contained and runs on the car alone. See the [Chinese setup and tuning guide](../../docs/line-tuning.zh-CN.md) and [wiring](../../docs/wiring.md).

The default (`USE_REV4_GEOMETRY = false`) is this car as measured: 44 mm wheels, 80 mm track, 15% trim limit and an 80-degree recovery gate. `true` selects the Rev4 front-drive CAD estimate (45 / 103.47 mm), which is not this build. The track width sets the encoder turn angle, so a wrong value makes every corner over- or under-turn.

The three spots form one row at the front. Looking forward, the left spot (wired to A2) is 35 mm left of the centre (A1) and the right spot (A0) is 35 mm right. `IR_PIN = { A2, A1, A0 }`; the threshold arrays are in left, centre, right order. On a centred 50 mm stripe the pattern is **W B W**. Measure the forward distance from the wheel axle to the spots on the floor for the [map replay](../../tests/COURSE.md).

## First run

1. Lift the wheels. For stationary readings set `START_ON_POWER_UP = false` or send `s` over USB. The 115200 monitor streams at 10 Hz even while stopped.
2. Set the three `WHITE_ON` and `BLACK_ON` pairs at the top of the sketch. Values are examples. Each white threshold must be below its black threshold. Between the two, the previous colour persists. There is no calibration sequence.
3. Check the left (A2), centre (A1) and right (A0) sensors one at a time: covering the physical left one must change `L=`. With W B W, both wheel targets should settle near +42.4 RPM. Send `v` to compare measured RPM and signed PWM. Check that both wheels physically turn forward.
4. With auto-start enabled the centre must stay black for 3 s. A swipe or `a` toggles operation, with a 1 s restart delay. A swipe also cancels countdown. Use `s` for an unconditional stop. `i` toggles streaming and `h` prints help. If the log says `NO_GESTURE`, use serial.

## Behaviour

Every 5 ms the sketch reads three 12-bit channels. While the centre is black and nothing is marked, an outer sensor nearing the tape edge steers the car toward it (up to 15% wheel speed difference). Four consecutive black samples on one side set a pending mark; from then on the car drives straight with no correction. The mark survives a short white gap. Two centre-white samples start `ADVANCE`: the car creeps forward `ADVANCE_MM` (sensor distance minus half the tape width) so the axle sits over the new line, then pivots toward the mark. If the marked outer sensor is still black after `DRIFT_CHECK_MM`, the car only drifted off the side of the tape: it pivots straight back and accepts black after `DRIFT_MIN_DEG`. Without a mark the car searches slowly toward the last observed line offset for up to 90 degrees, then sweeps back the other way to 90 degrees past where it lost the line, then stops.

A front spot can cross the same tape edge early in the turn. For a marked corner the default requires at least 80 degrees of encoder yaw, counted from when the mark was set, and two centre-black samples. Set `MIN_TURN_DEG` to zero to accept the first stable centre black. Search has no angle gate. A marked pivot that has not found the line after `MAX_TURN_DEG` (150) reverses into a search back past its start, so it can never swing round onto the line it came from. Recovery clears the mark and ignores the departing branch until both sides clear. With `TRACK_HAS_CROSSINGS = false` (default; the course has only corners) both sides black is ignored. With `true`, both sides black during approach overrides any mark. `JUNCTION` selects straight, left or right. A true T has no forward exit, so choose a side there.

Wheel PI runs every 20 ms with the original motor and encoder signs, measured counts per turn (2798 left, 2785 right), and a target speed ramp. Stalls, persistent reverse feedback and unsuccessful turns/searches stop both wheels. Restart explicitly. Green indicates following, cyan turning, flashing cyan search, flashing magenta lost, and flashing red a wheel fault.

## Verification

From the repository root, run the following and the [course replay](../../tests/COURSE.md).

```sh
arduino-cli compile --fqbn arduino:mbed_nano:nano33ble firmware/MECH368_LineFollow
g++ -std=c++17 -Itests/stubs tests/states.cpp -o states
./states
```

The target build used mbed_nano 4.6.0 and Arduino_APDS9960 1.0.4. Host tests cover state transitions, turn signs, stop inputs and fault handling. Actual optical levels, wheel response, mounting distance and grip still need bench checks.
