# Wand Hardware

[Back to documentation roadmap](../README.md#documentation-roadmap)

## Wand component placement

![Fusion 360 cutaway showing internal component placement](./images/PixelPanelWand.png)

The PixelPanel wand body and mounting parts were designed in Fusion 360 and
3D-printed using PLA+ filament. From the rear to the tip, the components are:

| Position | Component | Notes |
| --- | --- | --- |
| Rear | Power switch | Disconnects battery power from boost converter. |
| Rear assembly | MPU9250 IMU, boost regulator and 1S Li-ion charger/protection board | Micro-USB charging jack at rear. |
| Handle | 18650 Li-ion battery | Nominal 3.7 V, approximately 2300 mAh. |
| Middle | Momentary-contact pushbutton | Menu and control events. |
| Forward | Seeed Studio XIAO ESP32S3 with heat sink | USB-C data/programming jack opposite the button. |
| Nose | External Wi-Fi sheet antenna | Mounted away from tip LED wiring. |
| Tip | Common-anode RGB LED | Status indication and debugging. |

The schematic includes the GPIO assignments, decoupling capacitors, protection
diode and individual RGB LED resistors. Values are those of this particular
build; verify the exact modules, ratings, and wiring before constructing a new
wand.

## Mechanical design

The IMU was placed at the rear to be near the user's wrist rotation point.
This minimizes the lateral acceleration caused by swiveling the wrist, which
could otherwise be mistaken for intentional translation. As described in
[GestureRecognizer](./GestureRecognizer.md), the residual offset from the
pivot still affects swipe recognition.

The shell was printed in two halves held together by screws at the rear, middle
and tip. Internally, braces and mounts were printed to accommodate the
components. Some were mounted with screws, while others were hot-melt glued to
the shell. The hot-melt glue eliminated external screw heads that would be
uncomfortable for the user, but made rework somewhat painful because the parts
are semi-permanently installed. If I build another wand, I would rethink the
mounting of the switch and the XIAO to make them easier to disassemble. The
switch/button in particular is likely to wear or fail (which it did once during
testing).  

Once the Seeed Xaio is in place it is almost impossible to access its pins.  
It would have been good to stub out some access wires, on one or two unused GPIO
pins, to use for sync pulse signals for debugging with an oscilloscope.

I included a heat sink on the XIAO because the radio can create a noticeable
load in the enclosed shell. A future shell revision might include vent slots
near the heat sink.

The wand has molded-in hexagonal protrusions to keep it from rolling on a flat
surface. These also help keep the user's hand in the proper position and away
from the nose where the antenna is located.

## Radio antenna placement

Originally the sheet antenna was mounted horizontally in the bottom shell,
under the PWM wires feeding the tip LED. That arrangement caused transmission
problems. Moving it to the left side and rotating it 90 degrees greatly
improved communication. Keep the antenna separated from the LED wires and avoid
holding the wand by its nose.

The build photographs below still show the original antenna arrangement. Use
the description above for the revised placement.

## Power supply and battery runtime

The single 18650 battery provides a nominal 3.7 V, so a boost converter was
added to supply nominally 5 V. A series Schottky diode isolates the boost output
from USB power on the XIAO Vin rail. The fixed-output boost converter leaves
less voltage margin after the forward drop across this diode.

In hindsight, I should have included an adjustable boost converter. Adjusting
the boost converter to target 5.0 V at the XIAO's Vin pin would be ideal,
provided the resulting rail remains within the input ratings of both modules
under all operating conditions. See the measured voltage drops and startup
testing in [Lessons Learned](./LessonsLearned.md#power-supply-margin).

A 1S Li-ion charger/protection (BMS) board with a micro-USB charging jack manages
the cell. In this build the protection circuit cuts off discharge near 3.2 V.
The peak charge voltage is 4.2 V. The wand may also be operated solely from the
XIAO USB-C jack.

### Measured runtime and current

| Parameter | Value |
| --- | --- |
| Nominal battery capacity | 2300 mAh |
| Estimated usable capacity at BMS cutoff (85%) | 1955 mAh |
| Measured battery-only continuous runtime | ~8.5 hours |
| Estimated average battery current | ~230 mA (1955 mAh / 8.5 h) |
| Measured average USB input current | ~150–180 mA |
| Measured peak USB input current | ~300 mA |

The 85% usable capacity is an estimate, not a direct measurement of residual
cell capacity at 3.2 V. The 230 mA is therefore an estimated average battery-side
current, while the USB measurements were made at the USB input with the battery
off. The currents are not directly interchangeable because the supply voltages,
conversion losses and supply paths differ. Actual runtime depends on the cell
condition and use.

## Schematic

![Wand power, sensor, button, and RGB LED schematic](./schematics/WandSchematic.png)

The original schematic labels the rear charger as USB-C and the pushbutton as
a mode switch. In the assembled wand, the rear charge connector is micro-USB
and the switch generates single/double-click events; the XIAO's USB-C jack is
for data/programming. The schematic image is the original drawing pending
these label updates.

## Physical build

![Completed PixelPanel wand](./images/Wand.png)

*Assembled wand.*

![Wand opened to expose component mounts, battery, button and LED wiring](./images/WandSplitView.png)

*Split shell and component layout. This photo shows the original antenna
placement before the radio troubleshooting changes.*

![Rear view of the wand](./images/WandRearView.png)

*Rear view.*

![Compact three-board IMU, charge and boost converter assembly in its printed mount](./images/IMU_Charger_Boost.png)

*Rear assembly combining the IMU, charger, and boost converter in a printed
mount.*
