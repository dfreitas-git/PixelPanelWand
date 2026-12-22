# PoseEstimator Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/PoseEstimator.h`, `src/PoseEstimator.cpp`

## Responsibility

PoseEstimator converts the calibrated `IMUData` provided by
[WandIMU](./WandIMU.md) into a `WandPose` structure containing roll, pitch and yaw
(in radians). Its two main methods are `update()` and `getPose()`.
`setYaw()` can set the current yaw reference if required.

The challenge is that neither the gyro nor the accelerometer alone gives a
reliable orientation. Gyro integration responds quickly to rotation but drifts
over time. The accelerometer provides a long-term gravity reference for pitch
and roll, but movement acceleration can corrupt that reference.

The following illustration shows an example of how lateral acceleration introduces an apparent tilt error in 
the accelerometer-based orientation estimate, even though the actual orientation of the sensor remains unchanged.

![How movement acceleration affects tilt result](./images/AccelerometerTiltError.svg)

## Complementary filter
The choice to implement an adaptive accelerometer weighting was driven by the fact that during a vigorous swipe or thrust, the 
accelerometer is potentially least trustworthy at precisely the moment we want accurate orientation information.
Measuring the magnitude of movement-acceleration we are able to apply accel-based correction, to the gyro estimation,
in proportion to the amount of trust we have in the accelerometer results.

![Gyro prediction and accelerometer correction with magnitude-based trust](./images/PoseComplementaryFilter.svg)

On the first update, roll and pitch are initialized from the accelerometer and
yaw starts at zero. On subsequent updates:

1. The gyro predicts how far each angle has moved since the previous sample by
   integrating angular rate over the elapsed sample time.
2. The accelerometer independently estimates roll and pitch based on the
   measured direction of gravity.
3. The magnitude of the measured acceleration helps determine how much to trust
   that accelerometer estimate. If the magnitude is far from G, motion
   acceleration is likely present, so we reduce the correction.
4. The gyro prediction is gently corrected toward the accelerometer estimate
   when the latter is trustworthy.

The current code uses the same magnitude-based trust for both roll and pitch.
For an acceleration magnitude within 0.25 m/s² of G, trust is 1; at an error
of 1.5 m/s² or more it is 0. Between those limits, trust decreases linearly.
A reading near G does not prove the acceleration is purely gravitational,
so this is a useful heuristic rather than a perfect motion detector.

The nominal filter time constant is 0.5 s. This controls how quickly the
accelerometer would correct a trusted gyro prediction; under dynamic movement,
the effective correction becomes weaker. Roll correction follows the shortest
angular difference, avoiding a jump when crossing ±π.

The result is stable orientation during normal handling, with responsive
motion during a gesture. The trust thresholds and time constant were tuned
empirically on the actual wand.

## Yaw limitation

The accelerometer cannot correct rotation about gravity. Yaw is simply
integrated from gyro Z over time, without magnetometer correction. The yaw value
is included in outgoing packets, but it is not an absolute compass heading and
is not used as a reliable orientation reference for the current interactions.

## Notable items

- The main loop updates pose before calling [MotionEstimator](./MotionEstimator.md)
  because that class needs the current pitch and roll to estimate the gravity
  component of acceleration.
- The current implementation integrates body-axis gyro rates directly; it is a
  lightweight estimate for the wand's expected range of motion, not a full 3D
  attitude solution.
- If filter parameters are changed, test both stationary orientation stability and
  responsiveness during thrusts and swipes; both depend on the estimate.
