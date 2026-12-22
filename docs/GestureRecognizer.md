# GestureRecognizer Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/GestureRecognizer.h`, `src/GestureRecognizer.cpp`

## Responsibility

The recognizer combines three independent motion detectors: axial acceleration
and velocity for ThrustIn/ThrustOut, lateral acceleration for translational
swipes, and integrated Y/Z gyro rotation for wrist-flick swipes.

This is important because forceful thrusts often contain lateral acceleration
and some wrist rotation, while wrist flicks can produce substantial axial
acceleration due to the IMU's position relative to the wrist pivot. A single
threshold, or an unconditional decision based on whichever detector first
notices movement, tends to confuse these gestures.

![Three concurrent detectors and gesture arbitration](./images/GestureArbitration.svg)

## Candidate detection versus qualification

Tuning deliberately separates the initial detection of a possible gesture from
qualification of that gesture. All three candidates are tracked concurrently.

- **Thrust:** A candidate starts on significant axial acceleration relative to
  lateral acceleration. Its direction is captured at the start of movement.
  The peak directed velocity is tracked and the thrust is confirmed at the
  onset of braking, provided the peak velocity is sufficient. This helps keep
  latency low for timing-sensitive games.
- **Translational swipe:** Lateral right/up acceleration is integrated over a
  short window. The magnitude of that change in velocity determines whether
  the movement is significant; its angle gives the swipe direction.
- **Rotational swipe:** Y/Z gyro rates are integrated to estimate wrist
  rotation. Both sufficient peak rate and accumulated angular displacement
  are required. Reversal or timeout can reject the candidate.

The current arbitration rules give a fully qualified rotational swipe priority
on that update. A qualifying acceleration swipe is deferred if an axial thrust
is still being evaluated. If the thrust qualifies at braking, the thrust is
emitted; if it fails or times out, the deferred swipe can be emitted instead.

Gyro-qualified swipes use gyro-derived direction rather than acceleration
direction. This matters because an IMU behind the wrist pivot can move in the
opposite direction to the wand tip during a wrist flick. Acceleration-qualified
swipes use the direction derived from the lateral acceleration integral. Both
paths produce one `Swipe` event containing a continuous angle in radians
(0 = right, +π/2 = up, ±π = left, -π/2 = down).

## Tuning parameters

The following are the values are defined in `GestureRecognizer.h`. They are
empirical tuning parameters, not physical constants.  The values in this table are representative 
of a tested configuration and are provided to illustrate the relative magnitudes of the tuning 
parameters. These parameters may change as gesture recognition is refined. Refer to 
[GestureRecognizer.h](../include/GestureRecognizer.h) for the current values used by the firmware.

| Purpose | Parameter | Typical value |
| --- | --- | --- |
| Thrust start | `THRUST_START_ACCEL` | 1.5 m/s² |
| Axial/lateral start ratio | `THRUST_START_AXIAL_RATIO` | 0.70 |
| Thrust qualification | `THRUST_MIN_PEAK_VELOCITY` | 0.15 m/s |
| Thrust timeout | `THRUST_MAX_THRUST_MS` | 500 ms |
| Translation swipe start | `SWIPE_START_ACCEL` | 1.5 m/s² |
| Translation swipe qualification | `SWIPE_MIN_DELTA_V` | 0.4 m/s |
| Accumulation window | `SWIPE_ACCUMULATE_MS` | 120 ms |
| Rotational swipe start | `GYRO_START_RATE` | 1.5 rad/s |
| Rotation qualification | `GYRO_MIN_PEAK_RATE`, `GYRO_MIN_ANGLE` | 3.5 rad/s, 0.35 rad (~20°) |
| Rotation timeout | `GYRO_MAX_TIME_MS` | 250 ms |

THRUST_START_ACCEL must be low enough to capture the initial acceleration (and
therefore correct direction) of soft thrusts. Too high a value may cause the
braking phase to be mistaken for an opposite-direction thrust. Peak velocity,
accumulation, and angular displacement requirements help reject insignificant
movement after a candidate has started.

Avoid changing individual thresholds without checking their effects on both
thrust and swipe recognition. Test hard and soft thrusts, wrist-only and
arm-motion swipes, arbitrary swipe angles, and return strokes.

## Cooldown and rearming

Once a gesture is emitted, all candidates are reset. A shared lockout prevents
duplicate events or recognition of the return stroke. The recognizer rearms only
after at least 300 ms of cooldown, Y/Z gyro rate below 0.5 rad/s for at least
100 ms, and current axial and lateral acceleration magnitudes below 0.5 m/s².
Updates with an invalid elapsed time (nonpositive or over 100 ms) are skipped.

## Notable items

- `main.cpp` calls `update(imu, motion, dt)` at each successful IMU processing
  step (nominally 100 Hz). Pose is not passed directly to the recognizer in the
  current implementation; the motion estimate already incorporates roll/pitch.
- `getEvent()` returns the last `GestureEvent`, including its local sequence,
  timestamp, type, and swipe direction. The main loop compares sequence numbers
  to detect newly emitted events; just testing for a non-None event would not
  be enough because the last event persists.
- The main loop enqueues new events in [OutgoingEvents](./OutgoingEvents.md).
  That queue assigns its own shared event sequence for button and motion events.
- Design priorities are reliable low-latency thrusts, responsive swipes at any
  angle, tolerance for imperfect wand alignment, and minimal false gestures
  during casual handling.
