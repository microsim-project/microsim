# ATtiny1624

Microchip's 8-bit tinyAVR 2-series with 14 pins, 16 KB of flash, 2 KB of SRAM
and 256 bytes of EEPROM. It runs from its flash, an ELF or a HEX file, at up to
20 MHz from its own oscillator.

```rust,ignore
let u1 = microsim::part("ATtiny1624-SSU")?
    .rails(rails)
    .fuse("FREQSEL", 1)?
    .firmware(&std::fs::read("blink.elf")?)?
    .build("U1", &mut sim)?;
```

[Wiring parts](../../docs/guide/parts.md) has more on how to wire it.

FREQSEL has the oscillator at 16 MHz with 1, and at 20 MHz with 2, as shipped.
The main clock is a sixth of that after a reset, until the firmware changes the
prescaler.

PA0 is the UPDI pin as shipped. With RSTPINCFG at 0 it is a pin of the port, and
with 2 the RESET pin.

In the USARTs' open-drain mode TXD is driven high if DIR has it as an output,
which is an erratum of this size alone.

## Not modelled

These are faults, which stop the run and name what the firmware did. So is most
of what the datasheet rules out or leaves open. They are the same on every chip
of the 2-series.

- **UPDI**: a low level on its pin starts a communication, which has no model.
- **CLKCTRL**: a main clock from EXTCLK or a crystal, the crystal oscillator,
  the clock output on CLKOUT, and the calibration of the 16/20 MHz oscillator.
- **RTC**: a clock from a crystal or a pin, and the correction of the crystal's
  error with CORREN and a CALIB other than 0.
- **BOD**: sampled mode, and a detector that is on in sleep alone.
- **ADC0**: DACREF0 as an input while AC0 is disabled, and standby mode without
  RUNSTDBY during a conversion.
- **USARTs**: RS-485 mode other than in asynchronous mode, multi-processor mode
  in master SPI mode, a write of TXDATA with the transmitter off, a wait for a
  break while the receiver is off or at work, sleep modes that stop the clock in
  synchronous mode, and power-down mode during a frame.
- **SPI0**: SS pulled low during a byte that it sends as master, a byte as slave
  that starts with SCK away from its idle level, and a sleep mode that stops the
  clock while it is at work.
- **TWI0**: the time-out of an inactive bus, the command REPSTART, a collision
  of the slave, the general call address with the read bit, and a sleep mode
  that stops the clock while the master is at work.
- **TCA0**: a single-slope waveform while it counts down, and an event that
  controls the direction in the dual-slope modes.
- **TCBs**: SYNCUPD in the modes that an event starts, the noise canceller with
  ASYNC, and a clock from TCA0 while that counts events.
- **CCL**: OSC20M or OSCULP32K as the clock of a LUT, and FEEDBACK without the
  sequential logic.
- **CPUINT**: round robin scheduling with the compact vector table.
- **NVMCTRL**: the command CHER, and a reset while flash or the EEPROM is
  written.
- **Signature row**: what production measured of the oscillators and their
  supply.

The chip is not built with fuses that ask for the brown-out detector in sampled
mode or in sleep alone, or for OSCLOCK.

With the fuse CRCSRC, a flash without its checksum keeps the program from
starting, which is a finding.

The temperature sensor reads the temperature that a test gives with
`Config::temperature`. Without one, a conversion of it is a fault. The
calibration in TEMPSENSE0 and TEMPSENSE1 is made up, and the same in every chip.

These do not show in the run, and are no fault:

- The ADC and its amplifier have no error, and the comparator no offset.
- The TWI has no filter on its inputs.

<!-- hardware: ATtiny1624 -->
