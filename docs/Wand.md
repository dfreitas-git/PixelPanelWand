# Wand Class

[Back to documentation roadmap](../README.md#documentation-roadmap)

**Source:** `include/Wand.h`, `src/Wand.cpp`

## Responsibility

The active responsibility of the Wand class is driving the RGB LED in the tip.
It indicates the wand's state and error conditions and is handy for debugging.

Colors are specified as RGB values (0–255 per channel). The LED is common-anode,
so the class converts requested brightness to inverted PWM duty cycles.
The main program configures the channels for 4 kHz, 8-bit PWM.

- `setLED()` sets an immediate solid color.
- `setFlashingLED()` starts a sequence of flashes with the given color,
  on/off interval, and number of flashes.
- `updateLED()` advances the flash timing without blocking the main loop.
- `getFlashingState()` tells the caller whether a flash sequence is active.

## Notable items

- This class does not define the meaning of colors or flashes. The caller
  decides when to display a status or gesture indication; see the
  [README LED table](../README.md#wand-boot-up-and-controls).
- Flashing is non-blocking. When no flash sequence is in progress during
  normal operation, `main.cpp` restores the dim blue ready indication.
- The header still contains a legacy `WandState`, mode field, and internal
  recognizer. The active motion recognizer and pose/motion state used by
  the current main loop are independent objects, as shown in the
  [software architecture](./SoftwareArchitecture.md).
