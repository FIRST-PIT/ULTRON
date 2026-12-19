# Mecanum Auto V2 wheel test checklist

Nov 30, 2026 · @RK

On Dec 1, 2026, run the **Mecanum Auto V2** autonomous to confirm all four wheels drive the right way and the Pinpoint reads the right signs, before any more odometry tuning.

## Before you start

1. Install the latest build from Android Studio (or `./gradlew :TeamCode:installDebug`).
2. On the Driver Station, pick **Mecanum Auto V2** from the Autonomous list (group Test). It is an autonomous: after START it runs every step by itself, no gamepad.
3. Press INIT with the robot still. The screen must show `Pinpoint: OK` and "Wheel test: Forward, Left, Back, Right 0.5 ft, then Turn right 90". Any other text means the robot still has an old build.
4. Check both odometry pods are **goBILDA 4-Bar pods**: the code is set to `goBILDA_4_BAR_POD`. Swingarm pods or another brand need a different setting (see Troubleshooting).
5. Check the battery reads at least 12.5 V at rest (it sagged to 11.3 V under load on Nov 30).
6. Clear about 2 ft of floor around the robot and keep hands away from the wheels.

## Pod distance check (hand push)

1. Select **Mecanum Auto V2** and press INIT with the robot still, on the floor. The INIT screen shows the live Pose, starting at x 0, y 0.
2. Don't press START. Push the robot straight forward exactly 12 in (305 mm) along a tape measure: x should read about +305 (±10).
3. Push it straight left 12 in: y should read about +305, with x staying near 305.
4. Both off by about the same percentage (for example 280 instead of 305) means the pod type setting is wrong. A negative value means that pod counts backward (see Troubleshooting).
5. Press STOP (you can stop from INIT), then go on to Run the test. The pose is zeroed again at every START.

## Run the test

1. **Wheels off the ground:** set the robot on a box so all four wheels spin freely. Press INIT, then START.
2. During **Forward** the screen shows `Wheels FL FR BL BR +0.40 +0.40 +0.40 +0.40`, and the top of every wheel must roll toward the robot's front. Note any wheel that spins backward.
3. Fix any backward wheel (see Troubleshooting) and repeat until all four are right on Forward.
4. **On the floor:** mark the start with tape, robot facing forward. Press INIT with the robot still, then START.
5. The robot runs 5 steps with a 0.5 s pause between them: Forward, Left, Back, Right (about 6 in each, ending near the tape), then Turn right 90°.
6. When the screen says DONE, photograph it and fill in the Results table.

Each move stops when the Pinpoint has measured 6 in (152 mm), or after 1 s (2 s for the turn). "(timed out)" on a result line means the step did not get there.

## Results

A correct robot matches the Pinpoint expected column on every step, with heading within a few degrees of 0 on the four moves.

| Step | Wheels FL FR BL BR | Robot should | Pinpoint expected | Got (x, y, h) | Result |
| --- | --- | --- | --- | --- | --- |
| Forward | +0.4 +0.4 +0.4 +0.4 | Drive straight ahead 6 in | x +152, y 0, h 0 |  |  |
| Left | −0.4 +0.4 +0.4 −0.4 | Slide left 6 in, no turn | x 0, y +152, h 0 |  |  |
| Back | −0.4 −0.4 −0.4 −0.4 | Drive straight back 6 in | x −152, y 0, h 0 |  |  |
| Right | +0.4 −0.4 −0.4 +0.4 | Slide right 6 in, end near the tape | x 0, y −152, h 0 |  |  |
| Turn right | +0.4 −0.4 +0.4 −0.4 | Spin clockwise (seen from above) about 90° | h about −90 |  |  |

Send back this table and the DONE photo. The Turn right line's x and y are what we use to calculate the pod offsets.

## Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| A wheel spins backward on Forward (off the ground) | That motor's direction, or its cable is on the wrong port | Flip that motor's `setDirection` in `MecanumAutoV2` `init()`, or move the cable to the port its config name says |
| Robot spins in place on Forward | Both wheels on one side run backward | Flip both motors on that side |
| Forward and Back are right, Left/Right go diagonal or the wrong way | One wheel reversed, or mecanum wheels on the wrong corners | Re-check each wheel off the ground; seen from above, the rollers must form an X |
| Robot visibly slides sideways on Forward | Config names don't match the physical wheels | Check which wheel each port drives against `frontLeft`, `frontRight`, `backLeft`, `backRight` |
| Robot moves the right way but x or y has the wrong sign | That Pinpoint pod counts backward | Set that pod to `REVERSED` in `setEncoderDirections` (first = front/X pod, second = left/Y pod) |
| Robot goes forward but y changes instead of x, or a hand push left changes x | Pod cables on swapped Pinpoint ports | Front pod to the X port, left pod to the Y port |
| A hand push left doesn't change y (Left and Right steps time out, y stays near 0) | Both pod wheels roll the same way, so nothing measures sideways motion | Remount one pod at 90° so its wheel rolls sideways, and plug it into the Y port. Where the pods sit doesn't matter, only which way they roll. |
| Turn right spins clockwise but h reads about +90 | Pinpoint heading sign is opposite to what `MecanumAuto1` assumes | Report it: this causes the runaway right turn, fixed by flipping the heading sign in `MecanumAuto1` |
| Heading drifts several degrees on a straight move | A weak, slipping or reversed wheel | Off the ground, check every wheel spins freely at the same speed |
| "(timed out)" on a result line | Robot slower than expected, or the Pinpoint is not counting | Moved the full 6 in: raise `STEP_TIMEOUT_SEC` (`TURN_TIMEOUT_SEC` for the turn). Pose stuck at 0: check pod cables and that pods touch the floor |
| INIT shows `Pinpoint: MISSING` | Not named `pinpoint` in the config, or not on an I2C port | Fix the config; the wheels still run, on time only |
| Pinpoint distance off by the same percentage on x and y (hand push or tape) | Pod type setting doesn't match the pods | Swingarm pods: goBILDA\_SWINGARM\_POD. Other pods: setEncoderResolution with their ticks per mm. Change it in every Mecanum OpMode. |
