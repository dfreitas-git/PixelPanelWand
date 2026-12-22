# ClickButton Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/ClickButton.h`

## Responsibility

ClickButton handles the electrical debounce and decoding of the user's
momentary-contact switch. The input is active-low (using the ESP32's internal pull-up).
The main loop calls `update()` on each normal iteration.

The trick with a single button is that we cannot immediately classify the
first completed press as a single click, because it could be the first half of
a double-click. We need to wait a defined amount of time after the first
release to see if a second press occurs.

## State machine

![ClickButton state machine after electrical debounce](./images/ClickStateDiagram.svg)

Raw electrical transitions must remain stable for 20 ms to be accepted.
The state machine works with the resulting debounced DOWN and UP states:

- On the first DOWN it waits for release, regardless of how long the first
  press is held.
- On the first UP it starts the 300 ms double-click window.
- If the window expires without a timely second DOWN, it emits a single click.
  If a new DOWN is already present when the timeout is handled, it treats that
  press as the first press of the next click sequence.
- If a second DOWN is detected within the window, the classification is
  committed to a double-click. It emits the double-click on the second UP,
  even if the user holds the second press for longer than 300 ms.

The single-click latency is deliberate. The 300 ms window is a compromise
between a responsive single click and enough time for a comfortable double-click.

## Notable items

- The class returns `ButtonClick::None`, `Single` or `Double`; it never
  decides what those actions mean.
- The main loop converts Single/Double into `WandGesture::ButtonSingle` or
  `ButtonDouble` records and queues them with [OutgoingEvents](./OutgoingEvents.md).
- The boot-time calibration hold and calibration prompts use separate button
  handling; normal click detection begins only after gyro calibration.
- DEBUG_PRINT value 4 (in [Globals.h](../include/Globals.h))
  enables the button transition and timing traces used during
  debugging. A replacement physical switch and the shorter double-click window
  improved reliability during testing.
