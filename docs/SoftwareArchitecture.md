# Wand Software Architecture

[Back to documentation roadmap](../README.md#documentation-roadmap)

## Wand modules and design philosophy

The wand software consists of the top-level `main.cpp` and classes for IMU sensor
management, pose and motion estimation, gesture recognition, button decoding,
event queuing, radio communication, and tip LED control.

The goal was to keep each class focused on its own responsibility. For example,
the gesture recognizer decides whether a particular motion is a swipe or thrust,
but it does not decide what that gesture means to the PixelPanel. Likewise,
the button and LED classes do not define menu actions or status meanings.
`main.cpp` owns the active instances, passes data between them, and coordinates
when their methods run.

![Software data flow from sensors and button to PixelPanel](./images/WandDataFlow.svg)

The diagram shows logical data flow, not direct calls between adjacent classes.
The main loop reads the IMU, updates the pose and motion estimates, runs gesture
recognition, and fills the outgoing radio packet. Pose, angular velocity, and
estimated translational velocity are continuously updated values. Button clicks
and recognized motion gestures, on the other hand, are discrete events that
must not be lost or executed repeatedly.

Those events share a single [OutgoingEvents](./OutgoingEvents.md) queue and
sequence stream. The radio carries the latest continuous data plus one event
record per packet. The PixelPanel decides what actions to take.

## Startup sequence

![Wand startup and calibration sequence](./images/WandStartup.svg)

- Normal startup leaves the tip LED off and waits 100 ms for the power supply
  to settle before initializing the radio. With `ENABLE_SERIAL_DEBUG` enabled,
  a 2–5 second serial connection wait replaces the 100 ms delay.
- PWM channels are configured and the LED is kept off during ESP-NOW setup to
  reduce boot-time load. A radio initialization failure produces a flashing
  yellow tip and an IMU initialization failure produces a flashing red tip.
- The boot-time button hold requests optional accelerometer calibration.
  IMU initialization loads saved accelerometer calibration, if valid. After
  successful radio and IMU initialization, the tip lights red. The wand runs
  the six-position routine if requested.
- Each boot includes a stationary gyro bias calibration. While calibration is
  in progress, the normal main loop returns early; no normal packets or click
  events are produced. The normal click detector is initialized only after
  calibration completes.
- The firmware creates a new random session ID for the boot session; this is
  transmitted in every packet to help the receiving side distinguish reboots.

## Normal loop timing

| Operation | Nominal cadence | Notes |
| --- | --- | --- |
| Button polling | Every loop iteration | 20 ms debounce; 300 ms double-click window. |
| LED update | Every loop iteration | Non-blocking state updates; green and purple flashes use 250 ms intervals. |
| IMU internal sampling | 200 Hz configured | Sensor sample-rate divider set to 4. |
| IMU reads and estimators | 10 ms (100 Hz) | On a successful read; actual elapsed time is passed as `dt`. |
| ESP-NOW packets | 20 ms (50 Hz) | Scheduled within the successful IMU-read branch. |
| Radio statistics (debug) | 5 s | Requires serial debugging and `DEBUG_PRINT == 3`. |

These are intended cadences, not hard real-time guarantees. IMU reading,
processing, and radio submission run in the same main loop. The radio's
elapsed-time schedule advances by its nominal interval, so after a long startup
or delay there can be a period of catch-up limited by successful IMU reads.

## Configuration and debug

`include/Globals.h` defines GPIO assignments, PWM channels, calibration hold time,
sampling and packet intervals, gravity constant, and debug flags. Algorithm-specific
tuning parameters live in the individual classes.

- `ENABLE_SERIAL_DEBUG = 0` normally avoids serial connection delays during boot.
- With serial debugging enabled, `DEBUG_PRINT == 1` prints pose/motion diagnostics
  approximately once per second and `DEBUG_PRINT == 2` prints them while the button
  is held.
- `DEBUG_PRINT == 3` prints radio statistics; `DEBUG_PRINT == 4` traces button
  transitions, click events, and immediate radio submission errors.
- `GESTURE_DIAGNOSTICS` in `GestureRecognizer.cpp` enables accepted-event or
  detailed candidate/arbitration diagnostics.
- `MONITOR_GYRO` is intended to control an optional gyro trace after a thrust.
  The associated capture uses 200 samples (roughly two seconds at 100 Hz); the
  capture code currently mixes `#ifdef` and `#if` guards. Review those guards if
  enabling or removing this diagnostic.

The shared `MyLibraries/PixelPanelCommon/src/WandProtocol.h` is the contract
between the two projects. The packet's protocol version and magic number, rather
than an assumption about matching C++ structures, make it possible to detect
incompatible firmware.

## Where to begin when changing the firmware

`src/main.cpp` is the best entry point for timing, initialization, and module
interaction. For a specific behavior, see the corresponding class document in
the [README](../README.md#documentation-roadmap).

An important design principle is that the wand produces neutral measurements and
events. Scene selection, navigation state, and the meaning of each gesture belong
to the PixelPanel, not to the wand.
