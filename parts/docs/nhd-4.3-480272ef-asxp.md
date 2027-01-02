# NHD-4.3-480272EF-ASXP

A TFT panel of Newhaven Display with 480 by 272 pixels and a parallel RGB
interface of 24 bits, which suits a display controller such as the LTDC of an
STM32.

The model checks the timings of CLKIN, HSD, VSD and DEN, and has the picture of
the last complete frame. `Screen::image` returns it, with `None` for a pixel
whose data nobody knew, and `Screen::frames` counts the frames, so that a test
can wait for the next one.

DEN has to mark the pixels: the model has DE mode, in which HSD and VSD stay low,
and SYNC-DE mode, in which they have their pulses.

## What the specification leaves open

- **The edge at which the panel latches.** The table of the pins has the rising
  edge of CLKIN, and the figures the falling one. The model takes the falling
  edge. `Screen::latch_set` chooses the other.
- **The polarity of HSD and VSD.** The model takes either.
- **The back porch.** Its typical values only add up to the periods if the sync
  pulse is part of it, so the model counts from the start of the pulse.

## Findings

The run goes on after these if the test allows them, and
[reports them](../../docs/guide/findings.md):

- CLKIN outside 8 MHz to 12 MHz, or a duty cycle outside 40 % to 60 %.
- Less than 12 ns of setup or hold time at an input.
- A period, a pulse or a porch outside the specification's table, or a picture
  that is not 480 by 272.
- STBYB high less than 10 ms after the supply.
- A data line that floats, or whose level nobody knows, at a pixel.

## Not modelled

- SYNC mode, in which DEN stays low. It stops the run.
- The HSYNC period of 55 µs to 65 µs in the table of the AC characteristics,
  which the limits of the other table contradict.
- The backlight and its place in the power sequences.
- How long the picture stays once the signals stop. It stays for good.

<!-- hardware: NHD-4.3-480272EF-ASXP -->
