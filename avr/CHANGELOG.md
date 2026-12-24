# Changelog

What changes for users of `microsim-avr`.

## 0.2.0 (unreleased)

- ADC: ADIF and ADSC show the end of a conversion that ADSC starts 2 cycles
  after its last edge of the ADC's clock, as on an ATmega2560, and no longer 3.
  The interrupt is still requested at 3. The end of a single ended auto
  triggered one still shows at 3, and its interrupt is requested at 4, as in
  Microchip's core and on an ATmega2560.
- ADC: the first differential conversion after ADEN starts after a rise of
  CKADC2, as the later ones do, and so ends later than before.
- ADC: an auto triggered first differential conversion follows CKADC2, which
  the trigger does not reset, as on an ATmega2560. It was timed as one that
  ADSC starts before.
- ATmega32U4 and ATmega16U2: the USB device attaches to its bus at the new pads
  `DP` and `DM`, with the pull-up on D+, where clearing DETACH faulted.
- ATmega32U4 and ATmega16U2: the USB device hears resets, suspends, resumes and
  start-of-frame packets, with its 48 MHz clock from the PLL.
- ATmega32U4 and ATmega16U2: the control endpoints and the bulk and interrupt IN
  endpoints of the USB device take part in the host's transactions. An OUT to a
  bulk or interrupt endpoint faults.
- ATmega32U4 and ATmega16U2: with RSTCPU set, the end of a reset of the USB bus
  resets the chip but for its USB controller, and sets USBRF in MCUSR.
- Breaking: the models of the peripherals, such as `timer8` and `usart`, are no
  longer public, nor are the modules of the chips' families, such as `atmega48`.
  `CHIPS` has the descriptions. `Device` and its `Error` are at the root of the
  crate, and of its fields `name` and `part` are public. `Eeprom` is in `mega`.
  The chips, their `Config`, `Mcu` and `Standalone`, and the core in `cpu` stay
  as they were.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Timer/Counter2 counts asynchronously from TOSC1, with a watch crystal or,
  with EXCLK, a clock. Writes of its registers then wait for TOSC1, and ASSR
  has their busy flags. ASSR faulted before. It runs in ADC noise reduction,
  power-save and extended standby mode, and wakes the chip from them.
- Watchdog: a write that enables it counts from the oscillator's next edge, a
  cycle of it later than before, unless a WDR came while it was stopped. A
  time-out resets the chip three cycles of the oscillator later. Both are as
  on an ATmega2560. The ATmega16U2's watchdog is as before.
- Watchdog: a write with WDCE set while the timed sequence is open changes the
  settings, and one with WDCE and WDE set starts the sequence again, as on an
  ATmega2560. They faulted before.
- Breaking: `Config::param`, `param_force` and `set_fuse` fail with
  `microsim_core::part::SetupError`, which was a `String`. For an unknown fuse
  or parameter it lists those there are.

## 0.1.0

The first release, with the AVR core and the ATmega328P, ATmega168P, ATmega32U4,
ATmega2560 and ATmega16U2.
