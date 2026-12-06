# MECH 368 BLE remote control: upload and test

> **Note (final version):** the sketches in this folder already contain the bench-verified mapping (left = pins 5/6 + encoder D4/D7, right = pins 9/10 + encoder D2/D3, 44 mm wheels, 80 mm track). Section 2 below describes the check that found it. See `docs/wiring.md`.

Two sketches, one per Nano 33 BLE Sense Rev2:

- `MECH368_Car_BLE/MECH368_Car_BLE.ino` goes on the car (BLE peripheral, PI wheel speed control).
- `MECH368_Remote_BLE/MECH368_Remote_BLE.ino` goes on the handheld board (BLE central, tilt steering).

## 1. One-time setup (Arduino IDE)

1. Boards Manager: install **Arduino Mbed OS Nano Boards**. Select **Arduino Nano 33 BLE** for both boards.
2. Library Manager: install **ArduinoBLE**, **Arduino_APDS9960** and **Arduino_BMI270_BMM150**.
3. Optional: change `CAR_NAME` to something unique (for example `MECH368-TEAM7`) in **both** sketches.

## 2. Check motor and encoder mapping (car only, wheels lifted)

Your wiring table puts the left motor on DRV8833 AO1/AO2 and the right on BO1/BO2, but the code says left = channel B (pins 9/10) and right = channel A (pins 5/6). That is only correct if Arduino pins 9/10 go to AIN1/AIN2 on your board. Check before driving on the floor:

1. Upload the car sketch, leave the remote **off**, open Serial Monitor at 115200.
2. Send `1`. Only the **left** wheel should spin, **forward**, for 1 s, and the log should show `rpmL` around +45 and `rpmR` near 0.
3. Send `2`. Only the **right** wheel should spin forward, with `rpmR` around +45.

What to change if not:

| You see | Fix |
|---|---|
| `1` spins the right wheel | Swap `LEFT_IN1/IN2` (9, 10) with `RIGHT_IN1/IN2` (5, 6) |
| Correct wheel, but it spins backward | Flip that wheel's `*_MOTOR_FORWARD_SIGN` |
| Wheel spins forward but its RPM is negative, or `FAULT ... opposite` | Flip that wheel's `*_ENCODER_FORWARD_SIGN` |
| Wheel spins but its RPM stays ~0 and you get `STALL` | Encoder of the other wheel is being read: swap the encoder pins (2/3 with 4/7) |

Then try `f`, `b`, `l`, `r` (forward, back, turn left, turn right) and `s` to stop.

## 3. Measure the robot

In the car sketch set `WHEEL_DIAMETER_M` and `TRACK_WIDTH_M` (distance between the wheel centres). They turn [v, ω] into wheel RPM: `v_l = v − ωW/2`, `v_r = v + ωW/2`.

## 4. Pair and drive

1. Power the car (it advertises, RGB blinks blue slowly).
2. Power the remote. Its orange LED flashes and RGB blinks blue while it searches. Once connected the orange LED stops.
3. Hold the remote **flat, components up, USB plug pointing at you**. Both RGB LEDs turn green when the car is armed.
4. Tilt forward: the car drives forward. Tilt left: the car turns left. Level: stop.
5. If a direction is wrong, connect the remote to USB, send `t` to see `roll,pitch,v,w`, and flip `PITCH_SIGN` / `ROLL_SIGN` or set `SWAP_AXES`.

The car only starts moving after it sees the remote held level, after every connect, E-stop or fault, so it never jumps away.

## 5. Safety tests (these are pass/fail items in the project)

- **Failsafe:** while driving, unplug the remote's power. The car stops within 0.5 s and its orange LED flashes. The car's serial prints `FAILSAFE` / `BLE disconnected`.
- **Remote disconnect alert:** power off the car. The remote's orange LED flashes.
- **E-stop:** cover the remote's sensor with a finger (or press a button wired D2 to GND, or send `e`). The car stops and both RGB LEDs go red.
- **Recovery:** wave a hand over the **car's** gesture sensor (up, down, left or right swipe). RGB turns blue; level the remote to drive again. On the bench you can also send `g` to the car.

## 6. Not done yet

- **Battery monitor:** the code is there but off. Add a voltage divider to A7 (pin must stay under 3.3 V), an LED on D8, set `BATT_DIVIDER_RATIO` and `BATT_LOW_V`, then set `BATTERY_MONITOR_ENABLED = true`.
- IR line following and obstacle sensors.

## Status LEDs

| Car RGB | Meaning |
|---|---|
| slow blue blink | waiting for the remote |
| blue | connected, hold the remote level |
| green | driving |
| red | E-stop, wave over the car |
| red blink | stall or wrong direction, level the remote to re-arm |

The orange LED on either board flashes when the link is lost.
