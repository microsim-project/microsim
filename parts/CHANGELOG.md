# Changelog

What changes for users of `microsim-parts`.

## 0.3.0

Adds serial and parallel memories, an SD card, a display, audio parts and a USB
keyboard, and has the W25Q16JV program and erase its memory.

### Breaking changes

- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0, `microsim-loader` 0.3.0 and `microsim-proto`
  0.3.0.
- The W25Q16JV's `add` and `add_with_unique_id` return a `Flash`, which reads
  the memory without the bus. `Timing` has `cycles`, for how long a write takes,
  and `Requirements` has `write_deselect`.
- The `supply` of a `Description` is optional, as a transistor has none.
- A `Description` has the new fields `documents`, its datasheet and what else
  its model follows, and `symbols`, what the symbols of its parameters stand
  for. `Description::meaning` looks a symbol up, those of the outputs too.
- Needs Rust 1.95 or later. It was 1.91.

### New parts

- The P25Q16H, a serial flash memory of 16 Mbit.
- The MX25LM51245G, a 512 Mbit flash on one or eight data lines, in both
  packages. SFDP, suspend, the secured OTP, fast boot, the parity check and
  advanced sector protection have no model.
- The APS6408L-3OBM and APS6408L-3OBMX, 64 Mbit pseudo-static RAMs on eight data
  lines at double transfer rate.
- The APS512XXN-OBR and APS512XXN-OBRX, 512 Mbit pseudo-static RAMs on eight or
  16 data lines at double transfer rate, in both packages. Halfsleep, Deep Power
  Down and the partial refresh have no model.
- The W956D8MBYA and W956A8MBYA, 64 Mbit HyperRAMs. The differential clock and
  the partial array refresh have no model.
- The MT45W4MW16BCGB, a 4M × 16 pseudo-static RAM (CellularRAM) in three speed
  grades, with page mode, bursts and its registers. An asynchronous access after
  a burst without CE# high between them has no model.
- The W29N01HV, a 1 Gbit NAND flash with every command of its datasheet, and
  with blocks that are invalid or wear out as the test asks.
- An SD card, SDSC, SDHC or SDXC, in SD and in SPI mode, with the default and
  the high speed, write protection and the lock with its password. CMD56, the
  security commands and UHS have no model.
- The MP34DT05-A, a digital microphone with a PDM output, and the PCM5102A,
  PCM5101A and PCM5100A, stereo DACs with an I²S input, in the new group and
  feature `audio`. The de-emphasis of the DACs has no model, and their
  interpolation filter only its delay.
- The NHD-4.3-480272EF-ASXP, a TFT panel of 480 by 272 pixels with an RGB
  interface of 24 bits, which checks the timings and has the picture for a test,
  in the new group and feature `display`. SYNC mode, without DEN, has no model.
- The FM6047, a driver of 16 LEDs with a constant current each. Its soft reset,
  the detection of open LEDs and its configuration, but for one value, have no
  model.
- The 74HCS138, a 3-to-8 line decoder.
- The SSM3J372R, a P-channel MOSFET that switches a load to a supply, in the new
  group and feature `discrete`. The diode in it has no model.
- A USB keyboard at low or full speed, with the boot protocol, the idle rate and
  the LEDs, in the new group and feature `usb`. It has no strings and no remote
  wakeup.

### W25Q16JV

- The W25Q16JV programs and erases its memory, its status registers and its
  security registers, with their times and what protects them, reads on two and
  four data lines, wraps bursts, powers down and resets. Read SFDP Register and
  Erase / Program Suspend have no model.
- The W25Q16JV takes mode bits of 0xh, with which the RP2350's boot ROM reads,
  as those of Fxh. They were a fault.
- The W25Q16JV lets go of its data pins as /CS rises after a read in continuous
  mode that ran past its last address. It drove them from then on, which stopped
  firmware of the Pico SDK that reads the flash's unique ID.

## 0.2.0

Has the pins of a part in its `Description`, in place of a `Package`.

- Breaking: `Description::package` and the `PACKAGE` of the resistor, the
  capacitor and the crystal are gone. `Description::pins` has the pins, and the
  new `Description::numbers` gives the numbers of those with a name, such as
  the supply pins.
- Breaking: `testing::package_nets` and `testing::check_pinout` take the
  part's `Description`.
- Breaking: `Contents::check` fails with `microsim_core::part::SetupError`,
  which was a `String`.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Parts no longer report a clock at exactly their maximum frequency, such as
  30 MHz, whose period is no whole number of picoseconds.

## 0.1.0

The first release, with 74-series and 4000-series logic, memories, I/O
expanders, a PWM controller, a USB FIFO, a real-time clock, a thermometer, an
oscillator and passive parts.
