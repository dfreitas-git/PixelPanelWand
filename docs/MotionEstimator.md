# MotionEstimator Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/MotionEstimator.h`, `src/MotionEstimator.cpp`

## Responsibility

MotionEstimator uses calibrated `IMUData`, the current `WandPose`, and the
elapsed sample time to produce a `WandMotion` structure. The main loop calls
`update()` after pose estimation and accesses the result using `getMotion()`.

Motion estimation results are used by the GestureRecognizer to detect "Swipe-Left", 
"Swipe-Right", "Swipe-Up" and "Swipe-Down" wand movements.  These gestures in turn
can can be used to trigger effects in the PixelPanel games and animations.

We need movement acceleration rather than the combined acceleration that the
IMU measures, especially when the wand is tilted. We also need a useful
estimate of recent movement velocity without allowing small errors to accumulate
indefinitely.

## Removing gravity and estimating motion

![Motion processing from IMU and pose to the velocity and swipe estimates](./images/MotionEstimation.svg)

The current pitch and roll define the expected stationary accelerometer
reading in the wand's X/Y/Z frame. That contribution is subtracted from the
measured acceleration. See [WandIMU](./WandIMU.md) for the coordinate convention.

A small per-axis deadband (0.1 m/s²) removes residual acceleration from sensor
noise and imperfect gravity compensation.

To estimate velocity, the corrected acceleration is integrated over the sample
time (`v += a * dt`). However, a small acceleration error would cause an
unbounded velocity error if we simply integrated it forever. Instead, each
sample's velocity is multiplied by a decay factor:

```text
damping = exp(-dt / velocityTau)
velocityTau = 0.15 seconds
```

The longer the elapsed time, the smaller the multiplier and the more decay is
applied. This gives the velocity a consistent time-based decay even if the
sampling interval varies. It retains the response to short motions while
allowing the estimate to settle back toward zero.

## Swipe reference directions

The gravity-compensated Y and Z accelerations are rotated using roll to obtain
`aRight` (positive right) and `aUp` (positive up). These provide an intuitive
lateral reference for swipe detection even when the wand is rolled.

The active code computes these two signed components; the negative directions
are represented by negative values. 

## Notable items

- `ax/ay/az` are corrected accelerations in m/s². `vx/vy/vz` are damped
  wand-relative velocity estimates in m/s.
- Only the velocity estimates, not acceleration or an absolute position, are
  included in the radio packet. The recognizer also uses local acceleration.
- The damped velocity is deliberately a control signal rather than a precise
  measurement of inertial velocity or distance traveled. The firmware does not
  integrate it into an absolute position.
- See [GestureRecognizer](./GestureRecognizer.md) for how these estimates
  are used to distinguish thrusts from swipes.
