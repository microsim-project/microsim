# APS512XXN

A 512 Mbit pseudo-static RAM of AP Memory on its Xccela bus: eight or 16 data
lines at double transfer rate, with CLK at up to 200 MHz. ST's STM32U5A9J-DK has
one on the HSPI.

The model is of the APS512XXN-OBR and the APS512XXN-OBRX, which may be warmer and
so needs its refresh more often. It has the reads and writes with their bursts,
the mode registers, both widths, the latencies of 3 to 7 and Global Reset.

A chip starts on eight lines. Once the firmware sets MR8[6], the data are on 16,
an address is that of a word, and bit 10 of it is left out. The instruction, the
address and the mode registers stay on A/DQ0 to A/DQ7.

The refresh puts off a read with a variable latency by a number of clocks that
follows from the simulation's seed. So a controller has to wait for DQS/DM.

## Findings

The run goes on after these, and [reports them](../../docs/guide/findings.md):

- CLK faster than the latency of MR0 or MR4 allows, or with a short pulse.
- CE# or the data that change too shortly before an edge of CLK.
- Commands too close to each other or to the power-up.
- CE# low for longer than 4 µs, or 1 µs for the APS512XXN-OBRX, which keeps the
  memory from its refresh.

These stop the run, as the datasheet does not say what the chip does: a command
before the first Global Reset, an odd address, one beyond the memory, a write of
a single byte or word, and a reserved value of a mode register.

Memory that was not written, or that a Global Reset has cleared, has levels that
nobody knows. So does a linear read that goes on beyond the first half of the
memory, which is another die.

## Not modelled

- Halfsleep and Deep Power Down, which MR6 enters. A write of it stops the run.
- The refresh of a part of the memory (MR4[2:0]), which stops it too.
- The drive strength of MR0[1:0], which has no effect.
- The hold times, and the time from the last edge of CLK to CE#.

<!-- hardware: APS512XXN-OBR-BG, APS512XXN-OBR-BE, APS512XXN-OBRX-BG, APS512XXN-OBRX-BE -->
