# Six-corner replay

From the repository root, use a C++17 compiler.

```sh
g++ -std=c++17 -O2 -Itests/stubs tests/course.cpp -o course
./course
./course tests/course.world 60 45 60
./course ../mech368-rev3/sim/worlds/course.world 60
```

The optional arguments are the map path, centre probe distance ahead of the
axle (mm), wheel response time constant (ms, default 45), side probe
distance ahead of the axle (mm, default equal to centre), and three real-car
disturbances: right wheel speed error (%), start yaw (deg) and start offset
(mm, + = left). The last argument
allows a curved front edge. Lateral spacing comes from the sketch.

Both configurations used a straight row at lateral offsets of −35, 0 and +35 mm.
Each distance was tested with 25, 45 and 70 ms wheel lag. All 30 runs passed
the six gates in order (right, right, left, left, right, right), each with six
pivots and zero searches.

| Sketch setting | Diameter / track (mm) | Trim / minimum yaw | Distances ahead of axle (mm) | Passed |
|---|---|---|---|---|
| Rev4 front drive (`true`) | 45 / 103.47 estimated | 9% / 64° | 50, 54.5, 60, 65, 70 | 15/15 |
| This car as measured (default, `false`) | 44 / 80 | 7% / 62° | 45, 54.5, 60, 65, 75 | 15/15 |

Re-run after the 150-degree turn cap and two-way search were added: the default (44 / 80) passed 21/21 at 40, 45, 54.5, 60, 65, 75 and 80 mm with 25, 45 and 70 ms lag (80 mm uses 2 searches with 25/45 ms lag). Below about 38 mm ahead of the axle the replay fails.

With 45 ms lag the Rev4 model reached the finish in 66.0 simulated seconds
with spots at the chassis edge (54.5 mm), and 65.6 seconds at the estimated
bracket position (65 mm). Both include startup. The model assumes the actual
wheel geometry matches the selected setting. Verify the tread spacing on the car.

To repeat the cases in PowerShell, build `course.exe` and run the loop
below with the distances of the row that matches `USE_REV4_GEOMETRY`.

```powershell
foreach ($ahead in 45,54.5,60,65,75) {
  foreach ($lag in 25,45,70) {
    $run = ./course.exe tests/course.world $ahead $lag
    if ($LASTEXITCODE -ne 0 -or $run[-1] -notmatch '6 pivots, 0 searches') { throw "Course replay failed" }
    $run[-1]
  }
}
```

The included fixture copies the line and start pose from the earlier MECH 368
simulator. Its dimensions approximate the handout. The test runs the actual
sketch every 5 ms, models each optical spot with an 8 mm transition between
1000 and 3500 ADC counts, and feeds encoder counts back from the simulated
wheel motion. Each wheel tracks its ramped RPM command with first-order lag.
This bypasses the physical PWM response. There is no slip, electrical noise,
obstacle handling or collision check.

For each corner the test expects the matching turn state near the vertex,
then checks that the centre spot crosses a gate on the outgoing tape 130 mm
past the corner while facing along that leg. The test ends when the centre
spot comes within 25 mm of the final endpoint after all six gates. It does
not test end-of-line braking. A nonzero exit status indicates failure.

## Disturbed runs (2026-12-06, after the advance-before-pivot change)

The car on the floor did not follow the line, while the undisturbed replay
passed. With disturbances added, the previous logic passed only 40 of 150
runs: a 7% trim could not hold a straight against a few percent of wheel
mismatch, and corners ended at about 62 degrees. The current logic (15% trim,
straight once marked, advance ~29.5 mm before the pivot, 80-degree gate,
drift detection, no crossings) passes 149 of 150:
sensor distance 40, 45, 54.5, 65, 75 mm x lag 25, 70 ms x right wheel error
-6, 0, 3, 6, 10 % x start yaw -10, 0, 10 deg. The failure is 75 mm / 70 ms /
-6 %. Undisturbed: 21 of 21 (40 to 80 mm, 25/45/70 ms).

```sh
./course tests/course.world 54.5 45 54.5 6 10 0   # 6% wheel error, 10 deg start yaw
```
