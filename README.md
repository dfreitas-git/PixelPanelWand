# PixelPanelWand

The PixelPanelWand is the handheld controller for the PixelPanel, built around a
Seeed Studio XIAO ESP32S3 and an MPU9250 9-axis IMU. The firmware uses the Arduino
framework with PlatformIO.

The wand uses accelerometer and gyroscope readings to estimate its orientation
(roll, pitch, and yaw) and detect gestures (swipes and thrusts). It also reports
estimated wand-relative velocity, angular velocity, and button-click events.
This information is transmitted to the PixelPanel over ESP-NOW. The PixelPanel
decides how to interpret it based on the current scene, game, or menu.

The purpose of these documents is to give builders and future maintainers a
high-level understanding of the design, the responsibilities of each class, and
the reasoning behind the implementation. They complement the source code rather
than provide a line-by-line description of it.

## Documentation roadmap

### Software architecture and class overview

The top-level `main.cpp` is responsible for initialization and coordinating the
individual software modules. Each class has a separate responsibility. Most of
the data passing between classes is coordinated by the main loop.

![PixelPanelWand class and module overview](./docs/images/WandClassOverview.svg)

The diagram groups the active modules by responsibility. It is not a C++
inheritance diagram. For the order of processing, startup sequence, and how
information flows between the modules, see
[Software Architecture](./docs/SoftwareArchitecture.md).

#### Motion sensing and interpretation

- [WandIMU](./docs/WandIMU.md) — IMU readings, calibration, and wand coordinate system.
- [PoseEstimator](./docs/PoseEstimator.md) — orientation estimation and filtering.
- [MotionEstimator](./docs/MotionEstimator.md) — gravity compensation, acceleration, and velocity estimates.
- [GestureRecognizer](./docs/GestureRecognizer.md) — thrust and swipe detection and arbitration.

#### User interface

- [ClickButton](./docs/ClickButton.md) — button debouncing and single/double-click recognition.
- [Wand](./docs/Wand.md) — tip LED color and non-blocking flashes.

#### Communication

- [OutgoingEvents](./docs/OutgoingEvents.md) — shared queue for button and motion events, repetition, and event numbering.
- [WandRadio](./docs/WandRadio.md) — ESP-NOW transmission and the shared packet protocol.

### Hardware and build notes

- [Hardware](./docs/Hardware.md) — component placement, power supply, schematic, and physical build photographs.
- [Lessons Learned](./docs/LessonsLearned.md) — debugging observations, power-up measurements, and ideas for future hardware revisions.

## Wand boot-up and controls

The wand has a single momentary-contact button used by the PixelPanel to
navigate its menu system (enter with a single click and return with a
double click). Tilting the wand in pitch navigates menu items. Holding the button
during boot for approximately 2.5 seconds enters an optional six-orientation
accelerometer calibration routine; see [WandIMU](./docs/WandIMU.md).

During normal boot, place the wand on a stable surface and do not move it until
the gyro calibration is complete. The tip LED provides the following feedback:

| Tip LED | Meaning |
| --- | --- |
| Off during early boot | Power supply settling and radio initialization. |
| Flashing yellow | ESP-NOW initialization failed. |
| Flashing red | IMU initialization failed. |
| Solid red | Accelerometer calibration (if requested) and gyro calibration. |
| Dim blue | Ready to use. |
| One green flash | ThrustIn recognized. |
| Two green flashes | ThrustOut recognized. |
| Purple flash | ESP-NOW did not accept a packet for transmission. |

If initialization fails, power the wand off and try again. If the tip remains red,
make sure the wand is motionless. If the tip flashes purple frequently, check the
radio link and power supply. Do not wrap your hand around the tip, where the antenna
is mounted. See [WandRadio](./docs/WandRadio.md) for radio diagnostic counters.

## Charging and runtime

At the rear of the wand is a micro-USB jack for charging the internal 18650
Li-ion battery. A red light on the charger indicates charging, and a blue light
indicates charging is complete. Expect approximately eight hours of continuous
runtime from a fully charged battery. One battery-only test ran for about 8.5 hours
before the protection circuit disconnected the battery.

## Data jack

The USB-C jack on the bottom of the wand, opposite the white button, connects to
the XIAO controller for programming and serial monitoring. The wand may be operated
with USB power alone. The hardware includes a series Schottky protection diode
to prevent USB power from feeding back into the boost converter when both power
sources are connected. See [Hardware](./docs/Hardware.md) and
[Lessons Learned](./docs/LessonsLearned.md) for the circuit and startup considerations.

## Building the firmware

The project was developed in VSCode using PlatformIO. The build configuration is
in `platformio.ini`.

| Setting | Configuration in the supplied firmware |
| --- | --- |
| Environment / board | `seeed_xiao_esp32s3` |
| Platform / framework | `espressif32` / Arduino |
| IMU library | Bolder Flight Systems MPU9250, `@^1.0.2` |
| Shared library | `symlink://../MyLibraries/PixelPanelCommon` |
| Serial monitor | 115200 baud |
| USB build flags | `ARDUINO_USB_MODE=1`, `ARDUINO_USB_CDC_ON_BOOT=1` |

The shared library (files can be found at: https://github.com/dfreitas-git/MyLibraries) must be present relative to the project directory:

```text
PixelPanelWand/
    platformio.ini
    include/
    src/
    README.md
    docs/
MyLibraries/
    PixelPanelCommon/
        src/
            WandProtocol.h
```

1. Open the PixelPanelWand project in PlatformIO.
2. Update `upload_port` and `monitor_port` to match your XIAO's USB serial device
   (the checked-in settings are specific to the original Mac), or allow
   PlatformIO to detect the port if appropriate.
3. Configure the devices' actual station MAC addresses in the shared
   `WandProtocol.h`. Ensure both wand and PixelPanel are built with a compatible
   copy of this header; the supplied version is protocol v4.
4. Build and upload to the XIAO. Enable `ENABLE_SERIAL_DEBUG` in `Globals.h`
   when commissioning or running accelerometer calibration.
5. Test startup on USB and on battery alone, then check radio reception and
   calibration.

The current `platformio.ini` has the pinned Espressif platform version and library versions. 
Note that MyLibraries is a separate git repository that has been tagged.  After creating your
local git repository with git init, you can use "git checkout \<tag-version\>" to populate 
the MyLibraries files.
Preserve these known-working local toolchain and librarie versions when reproducing the build, especially
because the firmware uses the channel-based Arduino LEDC API and the older ESP-NOW send-callback signature.

## Credits

- Built by Dan Freitas, December 2026, in collaboration with ChatGPT during design and coding of this project.
