# Gyro and six-corner tests

From the repository root, build the actual sketch against host stubs.

```sh
g++ -std=c++17 -Itests/stubs tests/states.cpp -o states
g++ -std=c++17 -Itests/stubs tests/course.cpp -o course
./states
./course
./course tests/course.world 50 45 50 0.95 2 1000 4000 50
```

Arguments after the map are actual centre distance ahead of axle (mm), wheel lag (ms), actual side distance (mm), right wheel ground-speed multiplier, injected left heading disturbance (degrees at 5.5 s), white ADC, black ADC and configured axle-to-spot distance (mm). Omitting the final argument keeps the firmware setting. The instantaneous disturbance is sampled at 100 Hz, so keep it below 4 degrees for this test.

The state tests exercise calibration, both signs of heading correction, relative odometry, single-threshold classification, corners with disagreement between encoder and gyro angles, drift recovery, overlapping corner marks in both directions, synchronized exit ramps, stops and sensor faults. The replay uses an 8 mm optical transition, 50 mm tape and a simulated gyro with constant 0.7 deg/s bias. Wheel speed follows ramped targets with first-order lag, bypassing PWM dynamics. The right-wheel multiplier changes ground motion without changing encoder counts.

## Results for the 44 mm wheel and 80 mm track configuration

With both the simulated and configured sensor distances at 50 mm, the default run passed the six gates in order (R R L L R R) in 70.3 simulated seconds with no searches. Maximum absolute heading error at transition from TURN to FOLLOW was 1.9°. The replay also records the peak absolute error and overshoot in the first second after each return to FOLLOW. With a 2° left disturbance and right wheel ground motion scaled to 95% or 105%, both runs finished. From 6.5 to 12 s, maximum absolute heading deviation was 0.4° or less and lateral deviation was at most 4.2 mm.

| Firmware distance | White / black | Six-corner passes |
|---|---|---|
| Matches actual | 1000 / 4000 | 24/24 |
| Matches actual | 2000 / 4000 | 24/24 |
| Fixed at 50 mm | 1000 / 4000 | 15/24 |
| Fixed at 50 mm | 2000 / 4000 | 13/24 |

All 48 matched runs made exactly six pivots and zero searches. The state tests also replay the observed second right exit (2695, 3752, 3591), a mirrored left exit, interrupted clear intervals, a missing encoder, centre loss while locked and another corner in the same direction after rearming. The fixed-distance sweep shows sensitivity to incorrect mounting geometry.

Each row covers eight distances (40, 45, 50, 54.5, 60, 65, 75, 80 mm) and three wheel lags (25, 45, 70 ms). Both side spots are level with the centre. The PowerShell loop below runs the matched cases. To repeat the fixed-distance sweep, omit the final `$d` from the command and count successful runs instead of stopping at the first failure.

```powershell
foreach ($white in 1000,2000) {
  foreach ($d in 40,45,50,54.5,60,65,75,80) {
    foreach ($lag in 25,45,70) {
      ./course.exe tests/course.world $d $lag $d 1 0 $white 4000 $d
      if ($LASTEXITCODE) { throw "Failed $white $d $lag" }
    }
  }
}
```

A gate requires the expected pivot near the vertex, then the centre spot on the outgoing stripe 130 mm past the corner and facing down that leg. The test ends near the final endpoint. It does not verify end braking, actual motor response, mounting, changing gyro bias, IR noise or collision clearance.

# Obstacle detour replay

```sh
g++ -std=c++17 -Itests/stubs tests/obstacle.cpp -o obstacle
./obstacle [x offset mm] [radius mm] [range mm] [lag ms] [right wheel scale] [firmware diameter mm]
```

A straight 50 mm tape with a round obstacle 900 mm ahead. The two forward pairs (A3 left, A6 right) are modelled as five rays in a ±10° cone, 55 mm ahead of the axle and 20 mm either side; the reading falls linearly from 3900 at the range limit to 800 at contact. The body is assumed to reach 60 mm ahead of the axle, 70 mm behind and 55 mm to each side. A run passes when the body never touches the obstacle and the centre probe is on the tape, facing along it, in FOLLOW 1.7 m from the start.

With the firmware diameter equal to the true one, offsets −40, −20, 0, 20, 40 mm, radii 30, 50, 75, 100 mm, ranges 80, 120, 150 mm, wheel lags 25 and 70 ms and right wheel scale 0.95, 1, 1.05 all passed (360/360). Minimum clearance was 13–65 mm and the offset after rejoining was under 3 mm. With the firmware diameter fixed at 100 mm, 15 runs with larger obstacles touched it, so set the diameter at or above the real one. The replay does not model IR noise, obstacle colour, wheel slip or the real chassis outline.
