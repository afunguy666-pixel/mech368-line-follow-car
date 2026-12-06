# MECH 368 standalone line follower

Open [MECH368_LineFollow.ino](MECH368_LineFollow.ino) for the Nano 33 BLE Sense Rev2. Install Arduino_APDS9960 and Arduino_BMI270_BMM150. This sketch runs on the car alone.

This car uses a track-tuned `SENSOR_AHEAD_MM` of 50 mm. With 50 mm tape and a 10 mm coast allowance, the car targets 15 mm of forward travel before pivoting. If you move the sensors, start tuning from the measured axle-to-spot distance. Looking forward, left is A2, centre A1 and right A0. Check the three thresholds in that physical order.

**Power-up can start the wheels automatically.** Keep the car stationary with the centre sensor over white. Send `s` at 115200 to cancel automatic start. After calibration, a hand turn to the left should increase yaw. Check GYRO_SIGN before driving. Align with the stripe and send `a`. Send `g` to stop and recalibrate, `v` for measured RPM and PWM, or `i` to toggle streaming.

The gyro holds heading between corners. IR adds steering near an edge. Encoder speed and gyro yaw give a relative path estimate in fwdMm and leftMm. A marked corner advances the axle, then turns to the previous reference ±90°. Completion requires both a heading error within 3° and stable centre black. Both motors then coast for 50–140 ms and share a 320 ms forward ramp. Heading correction stays active. While turn=LOCKED, neither side probe can steer or request another pivot. Both wheels must advance at least 60 mm, then wood/black/wood must persist for 120 ms before turn=READY. Continuous centre loss for 60 ms while locked stops the car. Drift and slip affect the estimate.

See the [Chinese setup and tuning guide](../../docs/line-tuning.zh-CN.md), [wiring](../../docs/wiring.md) and [host tests](../../tests/COURSE.md).
