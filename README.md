# The least cost-effective repair in the world: VIDEX VLF-H045Z on an ATtiny84

*[Українською](README.uk.md)*

My VIDEX VLF-H045Z flashlight died because of its microcontroller. Nobody publishes the original firmware, so I replaced the chip with an **ATtiny84** and new firmware. Then the same happened to a second flashlight of the same model, the one I had been comparing the first with. Both now run on an ATtiny84. This repository has the code, ready-made hex files and a schematic traced from the board.

The firmware was written by Claude (Anthropic's AI). I did the soldering, the measurements and the testing on the real flashlights.

## Two versions

| | `factory` | `personal` |
|---|---|---|
| Idea | behaves like the original | what I wanted instead |
| Modes | high, low, strobe, red, red flash, off | high, low, strobe, red, off |
| Strobe | 3.07 Hz, as measured on an original | 10 Hz |
| Right button, short press | sensor and light together | only the sensor, in any light mode |
| Battery connected | all five LEDs flash, then D17 | charge shown for 2 s |
| While charging | the light is locked | light and sensor work as usual |
| Wave sensor in strobe | as sensitive as in the other modes | stricter, so the strobe does not trigger it |

In both versions the charge LEDs stay lit while the light is on, holding the right button shows the charge, and a wave of the hand switches the light on and off while the sensor is active.

**Tested:** `personal` runs in both flashlights. On the first one I also waited for a full charge: five steady LEDs at 4.20 V on the cell. I compared `factory` with an original while that one was still alive: modes, both buttons and the wave sensor behaved the same. Since then its charge levels, charging display and switch-off voltages have changed (all based on measurements of the original), and in this form `factory` has not yet run on a flashlight.

## Is your board the same?

The replacement worked on both boards I have:

- **ESEN146-A-V1** (micro-USB), the one the schematic was traced from;
- **ESEN146A-Type-C-V3.1** (Type-C), which had an FMD FT61EC22A. The controller pins and the changes are the same.

Check the pins against the schematic before soldering anyway.

![Schematic](hardware/schematic_en.svg)

Dashed orange parts are assumptions I have not verified.

## What to change on the board

1. Remove the dead U3 and solder an ATtiny84 in SOIC-14 in its place, pin 1 to the dot.
2. Move the D13 cathode from pad 4 to pad 7. Pin 4 of the ATtiny84 is RESET.
3. Feed pin 12 from USB 5 V through a divider: 47 kΩ in series, 100 kΩ to battery minus. This is how the chip knows that USB is connected.
4. Check for shorts between neighbouring pins before connecting the battery.

**Check U2 as well.** It is the battery protection chip, an XB3303A (marked `3A..`, SOT-23). Without it nothing protects the cell from a short circuit or, while charging, from overcharge.

While the new chips are on their way, I tried two stopgaps:

- **2N7002K: do not use it.** It loses up to 0.58 V at full light and about 0.4 V while charging. My firmware then cannot see the real cell voltage, so the charge display stands still while charging (with the original controller it did move), and the charger sometimes reported "full" too early.
- **A jumper** between battery minus and board ground: the display and the charging work correctly, but there is **no protection at all**. Charge only while you watch it. This is temporary; an XB3303A belongs there.

## Flashing

> **Disconnect the battery and USB first.** The programmer powers the board. Do not switch the light on while it is connected: at 5 V the current is too high.

| ATtiny84 pin | 1 | 4 | 7 | 8 | 9 | 14 |
|---|---|---|---|---|---|---|
| USBasp | VCC | RST | MOSI | MISO | SCK | GND |

```
avrdude -c usbasp -p t84 -B 10 -U flash:w:hex/videx_light_factory.hex:i
```

Leave the fuses at their factory values: `L:62 H:DF E:FF`.

If USBasp answers "could not find USB device" or "Broken pipe", unplug it and plug it in again.

## Calibrating the battery reading

The internal voltage reference differs from chip to chip, and the ready-made hex files are calibrated for my first one. My two chips differ by almost 4 %, about 0.15 V, which is a whole step of the charge display. So calibrate yours:

1. Flash `tools/videx_calib` and measure the voltage between pins 1 and 14 with the programmer connected.
2. Read the result: `avrdude -c usbasp -p t84 -B 10 -U eeprom:r:calib.bin:r`. The first two bytes are the sum, low byte first.
3. Calculate `VREF_MV = voltage in mV × sum / 65536`. Mine were 5035 × 13409 / 65536 = 1030 for the first chip and 5070 × 13814 / 65536 = 1069 for the second.
4. Put the number into `VREF_MV` in the firmware and build it.

## Building

You need the Arduino IDE or `arduino-cli` with [ATTinyCore](https://github.com/SpenceKonde/ATTinyCore) (I used 1.5.2). Select ATtiny84, 1 MHz internal. The firmware sets its own 4 MHz clock.

Choose the version with `#define PERSONAL` at the top of `firmware/videx_light/videx_light.ino`: 1 for `personal`, 0 for `factory`.

## How the wave sensor works

I recorded the original through the receiver of the repaired board (`tools/videx_ir_sniffer`). The recordings fit a **continuous 38 kHz carrier**. The receiver gets used to a steady signal and goes silent, and any movement in front of it gives a short pulse. My first attempt with short bursts caught about 15 waves out of 20. With the continuous carrier it works like the original.

## Charge display and switch-off

The levels were measured on an original with a lab supply in place of the battery:

| LEDs | 1 | 2 | 3 | 4 | 5 |
|---|---|---|---|---|---|
| From | | 3.65 V | 3.80 V | 3.97 V | 4.07 V |

A single blinking LED means the battery is nearly empty.

The light switches off when the battery drops to (measured with the light off):

| High | Low | Strobe | Red | Red flash |
|---|---|---|---|---|
| 2.95 V | 2.75 V | 2.82 V | 3.03 V | 2.89 V |

**While charging**, the top LED blinks and the others are steady. All five steady means full. The charger's CHRG output (TC4056A pin 7) shares a wire with D15, so D15 stays lit while the cell is charging.

The charge current raises the voltage the chip sees a little. The firmware learns by how much: it compares the voltage before USB is plugged in and right after, and subtracts the difference. So connect the battery first, then USB.

## Known limits

- Not yet tested with a new XB3303A: the chips are on their way.
- With a 2N7002K in place of U2, the strobe sometimes triggered the wave sensor by itself, with the original controller too.
- The switch-off voltage of the red flash (2.89 V) is my own choice, not measured on the original.
- The original's timings were taken from 30 fps video, so they are accurate to about 0.03 s.
- One threshold is a guess: how long the left button must be held in sensor mode to count as a long press (0.5 s).

This is a hobby project, not connected with VIDEX. Lithium cells can catch fire: you do this at your own risk.
