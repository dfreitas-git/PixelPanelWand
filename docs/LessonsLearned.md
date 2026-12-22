# Lessons learned

[Back to documentation roadmap](../README.md#documentation-roadmap)

## Power supply margin

The PixelPanel wand has a rather tight power supply margin. We are using a
single 18650 Li-ion battery driving a nominal 3.7 V to 5 V boost converter. The
output of the converter requires reverse-current protection because connecting
a USB cable to the XIAO also energizes its Vin rail. Without isolation, that
voltage could be driven back into the boost converter output.

- I used a fixed 5 V boost converter, but in hindsight an adjustable boost would
  have been better. I could have compensated for the protection diode's forward
  drop to target 5.0 V at the XIAO Vin pin, while respecting the input ratings of
  the XIAO and the IMU breakout.
- I also should have included a battery voltage monitor. A voltage divider
  sized for the ADC input range could have been connected to an unused GPIO
  configured as an analog input, allowing the wand LED to warn that the battery
  is getting low.
- Along the same lines, it would have been nice to stub out accessible extension
  wires on a few unused GPIO pins. They come in handy for scope sync pulses
  during debugging. Because of tight mounting constraints, once the XIAO is
  installed you can't easily reach the pins.
- I used a Schottky diode to minimize forward voltage. The SR560 (60 V/5 A)
  was just what I had in the hobby bin. A different diode chosen for the actual
  load current, reverse-voltage requirements and forward drop might improve the
  margin. Examine forward voltage at the expected running and peak currents
  rather than only at very low test current. USB input current during normal
  operation varied roughly from 100 mA to 300 mA, with brief peaks.
- Startup load sequencing: to minimize boot-time current spikes, I kept the
  wand-tip LED off during radio initialization and deferred IMU initialization
  until after the radio setup succeeded. The LED illuminates after both are
  initialized.

### Testing methodology

I did not observe boot failures until testing the wand without USB connected.
With just the battery, the boost converter, protection diode and wiring are all
in the picture, and that's when I noticed some failures. Successful USB
operation and USB-to-battery transitions did not adequately exercise
cold-start battery-only conditions. I needed to test with a substantially
depleted battery and no USB connection to ensure reliable boot operation.

### Measured results

I measured approximately 350 mV forward drop across the SR560 during normal
operation, and about 50 mV additional drop during radio initialization.
After deferring LED illumination, there were zero failures in 35 consecutive
cold boots under the tested conditions.

See [Hardware](./Hardware.md#measured-runtime-and-current) for the measured
battery runtime and USB input current.

A future hardware revision could use a lower-forward-voltage Schottky diode or
a properly rated MOSFET-based reverse-current protection circuit.

## Power-up waveforms

Trace colors in the following captures:

- Yellow: boost converter output.
- Purple: XIAO Vin.
- Light blue: XIAO 3.3 V output.
- White: boost output minus Vin (the Schottky diode's voltage drop).
- Green (radio captures): a diagnostic sync pulse used to trigger the scope.

![Oscilloscope capture of initial power-up](./images/PowerUpWaveforms.png)

*Initial power-up.*

![Oscilloscope capture of radio initialization](./images/PowerRadioUpWaveform1.png)

*Radio initialization takes approximately 40 ms in this capture.*

![Zoomed oscilloscope capture of the voltage drop during radio initialization](./images/PowerRadioUpWaveform2.png)

*Zoomed view: the Schottky forward drop increases by about 50 mV under the
higher radio load.*

## Mechanical and radio lessons

The antenna relocation and switch replacement were both important reliability
improvements. See the [hardware build notes](./Hardware.md) for the antenna
placement and the reasons for making the next version easier to disassemble.
