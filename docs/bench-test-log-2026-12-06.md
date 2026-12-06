# MECH 368 BLE car + remote: test progress (2026-12-06)

## Setup on this laptop
- Arduino IDE at `D:\Arduino\Arduino IDE`. Command-line tool used: `resources\app\lib\backend\resources\arduino-cli.exe`.
- Board: **Arduino Nano 33 BLE** (Mbed OS Nano Boards 4.6.0).
- Libraries: ArduinoBLE 2.1.1 (installed today), Arduino_APDS9960 1.0.4, Arduino_BMI270_BMM150 1.2.4.
- Sketches: `Documents\Arduino\ble-remote\MECH368_Car_BLE` and `...\MECH368_Remote_BLE`.
- Close the IDE Serial Monitor before uploading, or the upload fails with "No device found".
- Ports seen today: car = COM6, remote = COM9 (Windows may assign others).

## Done and passed
| Step | Result |
|---|---|
| Compile car + remote | Both compile clean (car 34% flash, remote 36%) |
| Upload car | OK, sketch runs, BLE starts |
| Encoder check (hand-turn each wheel 1 rev forward) | Left 2798 counts, right 2785 counts, 0 invalid. Code expects 2780. |
| Motor bench test (wheels lifted, serial `1` / `2`) | Each wheel spins alone, forward, settles ~50 RPM for a 45 RPM target |
| Upload remote | OK, IMU and proximity sensor work |
| Remote tilt directions (serial `t`) | Far edge down -> v > 0 (forward). Left edge down -> w > 0 (turn left). Flat -> 0. No sign change needed. |

## Code changes made (car sketch only)
1. **Encoders were swapped vs. the code.** Now: LEFT = D4/D7 (forward sign -1), RIGHT = D2/D3 (forward sign +1).
2. **Motors were swapped vs. the code.** Now: LEFT = pins 5/6 (forward sign -1), RIGHT = pins 9/10 (forward sign +1).
   So your wiring table (left = DRV8833 A, right = B) was right; the original code had it backwards.
3. **Geometry from your measurements:** WHEEL_DIAMETER_M = 0.044 (radius 2.2 cm), TRACK_WIDTH_M = 0.080 (8 cm).
   The car board on the robot already has all three changes uploaded.

## Notes
- The remote's proximity E-stop fired 3 times while it was being held: a finger was probably near the sensor. Hold the remote by its edges. If it keeps happening, lower `PROX_COVERED` (15) in the remote sketch, e.g. to 5.
- With 44 mm wheels, full forward tilt (0.25 m/s) asks for ~108 RPM; the car scales it down to its 100 RPM limit. That's expected.
- At the end of today's session a board stopped powering up after the USB cable was pulled out. Windows saw no device. Check the cable, the USB port and the wiring for a short before tomorrow.

## Still to do (needs both boards powered)
1. Confirm the board that went dark powers up again.
2. Car on USB (wheels lifted), remote on battery or power bank. Hold remote flat -> car RGB blue then green.
3. Tilt forward -> both wheels forward; flat -> stop; tilt left -> right wheel forward, left back.
4. Cover remote sensor -> E-stop (red). Wave over the car's board -> released.
5. Switch remote off -> car stops within 0.5 s, orange LED flashes (failsafe).
6. Power off the car -> remote's orange LED flashes.
7. Then on the floor at low tilt.
