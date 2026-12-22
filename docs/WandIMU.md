# WandIMU Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/WandIMU.h`, `src/WandIMU.cpp`

## Responsibility

WandIMU interfaces to the MPU9250 IMU module over I2C (the TwoWire interface,
address 0x68). It initializes the sensor, loads and applies calibration data,
and provides an `IMUData` structure on every successful `read()`.

The sensor values are calibrated but not yet interpreted as pose or motion.

| Data | Units | Use |
| --- | --- | --- |
| Accelerometer X/Y/Z | m/s² | Gravity-based orientation and acceleration estimates |
| Gyro X/Y/Z | rad/s | Orientation prediction and rotational gesture detection |
| Magnetometer X/Y/Z | µT | Read but not calibrated or used by the current estimators |
| Temperature | °C | Available from the sensor |

The configured gyro range is ±1000°/s, with 184 Hz low-pass filter bandwidth
and a nominal 200 Hz sensor sample rate. The main loop reads the sensor at
100 Hz. On a failed sensor read, the normal processing branch is skipped.

## Wand coordinate system

![Wand coordinate convention and positive rotation directions](./images/WandCoordinates.svg)

Translation (wand-relative):

- +X = forward / toward wand tip; -X = backward / toward handle.
- +Y = right; -Y = left.
- +Z = down; -Z = up.

Rotation:

- +Roll = clockwise/right, viewed from the rear looking toward the tip.
- +Pitch = front/tip up.
- +Yaw = clockwise viewed from above.

These are the intended wand-frame conventions for the installed sensor. An
accelerometer at rest reports specific force opposite physical gravity: with
the wand flat, level and face up, the expected Z reading is approximately -G.
Do not confuse the direction of gravity with the sign of the sensor reading.

## Accelerometer calibration (occasional)

Accelerometer offset and scale factors generally need to be set once when the
wand is built, or after changing its IMU. They are saved in ESP32 non-volatile
storage (NVS) using Preferences. The values are loaded during `begin()` if the
stored calibration version and values pass validation.

To enter calibration, connect a USB-C cable to the Seeed Xaio, enable serial debugging
(see [Globals.h](../include/Globals.h)) and hold the button during boot
for about 2.5 seconds. Follow the serial-monitor prompts. For each of the six
orientations, place the wand motionless, then press and release the button.
The code averages 200 samples per position, nominally 10 ms apart.

For each axis, the midpoint of the positive and negative measurements gives
the bias. The half-span between the two measurements gives the sensitivity;
the scale factor is chosen so that this half-span corresponds to G. Each
subsequent accelerometer reading is corrected as:

```text
corrected = (raw - bias) * scale
```

Invalid or reversed measurements are rejected, and the previous calibration is
retained if the newly calculated values fail validation.

The calibration button handler intentionally uses simple blocking press/release
debouncing. [ClickButton](./ClickButton.md) handles normal operation separately.

## Gyro calibration (every boot)

The zero-rate gyro bias is measured each time the wand is turned on because
gyro offset can vary between sessions. The tip is red during this process.
Set the wand down and keep it still until it changes to blue.

`runGyroCalibration()` averages raw gyro readings over about two seconds of
stationary operation. If any gyro axis exceeds 0.05 rad/s, the accumulated
samples are discarded and the calibration interval is restarted. The resulting
bias for each axis is subtracted from normal gyro readings. This boot-time bias
is not saved to the accelerometer calibration record.

## Notable items

- WandIMU provides sensor measurements and correction constants. Interpretation
  belongs to [PoseEstimator](./PoseEstimator.md), [MotionEstimator](./MotionEstimator.md),
  and [GestureRecognizer](./GestureRecognizer.md).
- The IMU is mounted near the user's wrist pivot to reduce acceleration caused
  by wrist rotation. The offset is not zero, which is important when distinguishing
  wrist-flick swipes from translational gestures.
- No absolute position tracking or magnetometer-based yaw correction is currently
  performed.  This means yaw results will drift significantly and should be avoided
  until a correction method is added to the project.
