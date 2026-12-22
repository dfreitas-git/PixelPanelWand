# WandRadio Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/WandRadio.h`, `src/WandRadio.cpp`

## Responsibility

WandRadio handles communication with the PixelPanel via ESP-NOW. The
`begin()` method configures the Wi-Fi station interface, initializes ESP-NOW,
registers the send callback and adds the PixelPanel as a peer. The peer uses
the current Wi-Fi channel (channel 0 in the peer configuration) and is
configured without encryption.

`main.cpp` populates a `WandPacket` and calls `send()` approximately every
20 ms (50 Hz). This rate is adequate for the movements the wand monitors.
WandRadio does not interpret any of the measurements or events.

## Shared protocol

The radio MAC addresses and packet definitions are in the shared file
`MyLibraries/PixelPanelCommon/src/WandProtocol.h`. Both projects should be
built using compatible copies of this file. Set the MAC addresses for the
actual pair of devices when building another wand/panel.

| Packet data | Purpose |
| --- | --- |
| Magic and protocol version | Identify the expected packet format; current version is 4. |
| Session ID | New random ID at wand startup to help identify a reboot. |
| Packet sequence and timestamp | Identify the individual packet and when the wand generated it. |
| Event sequence, timestamp, gesture and swipe direction | Identify a discrete motion or button event independently of the packet. |
| Roll, pitch, yaw | Estimated orientation, in radians. Yaw is uncorrected. |
| gx, gy, gz | Calibrated angular velocity, in rad/s. |
| vx, vy, vz | Damped wand-relative velocity estimate, in m/s. |
| Mode | Legacy field set to Scene; v4 comment indicates the panel ignores it. |

The protocol also defines `GestureEvent`, and a magic/version pair makes it
possible for the receiving firmware to reject incompatible packet definitions.
Packet timestamps come from the wand's clock; any receiver-side age calculation
needs to account for the separate clock origins.

The panel is responsible for interpreting the data and events. A gesture may
mean something different depending on the active game, scene, or menu.

## Submission versus delivery

ESP-NOW transmission is asynchronous. The immediate return from `esp_now_send()`
indicates whether the Wi-Fi subsystem accepted the packet for transmission.
The send callback occurs later and reports success or failure at the transport
level; it does not confirm application-level processing by the PixelPanel.

The radio keeps four atomic counters, since the callback runs in a Wi-Fi task:

| Counter | Meaning |
| --- | --- |
| Accepted | The immediate API call returned ESP_OK. |
| Rejected | The immediate API call returned an error. |
| Delivered | The callback reported ESP_NOW_SEND_SUCCESS. |
| Failed | The callback reported a delivery failure. |

`printStats()` computes success rate over completed callbacks (delivered divided
by delivered + failed), not over all submissions. At the moment a snapshot is
printed, an accepted transmission may still be waiting for its callback.

In the current firmware, the main loop flashes the tip purple only if `send()`
returns false (immediate rejection). A later callback failure is counted but
does not itself trigger a purple flash.

## Repeated events

It is the [OutgoingEvents](./OutgoingEvents.md) class, not WandRadio, that sends
the same logical event in four accepted packet submissions. There is no explicit
application-level acknowledgment or immediate four-attempt retry loop.

The intended receiving-side architecture uses event sequence numbers to prevent
receiving the same click or gesture multiple times from producing duplicate
actions. Packet sequence numbers and event sequence numbers serve different
purposes.

## Troubleshooting

- Enable serial debugging and set `DEBUG_PRINT = 3` to display transport
  statistics every five seconds (set in [Globals.h](../include/Globals.h)). 
  Use `DEBUG_PRINT = 4` to trace immediate submission errors .
- Ensure the station MAC addresses and protocol versions match the paired
  devices, and that the antennas have adequate separation from wiring.
- During wand testing, moving the sheet antenna away from the tip LED wiring
  resolved unreliable communication. See [Hardware](./Hardware.md) for the
  antenna placement.
