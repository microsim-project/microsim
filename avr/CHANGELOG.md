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
  start-of-frame packets, with its 48 MHz clock from the PLL. A transaction with
  the device faults.
- Breaking: `usb::placed` and `Usb::placed` take the controller's `usb::Pads` in
  place of its VBUS pad.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Timer/Counter2 counts asynchronously from TOSC1, with a watch crystal or,
  with EXCLK, a clock. Writes of its registers then wait for TOSC1, and ASSR
  has their busy flags. ASSR faulted before. It runs in ADC noise reduction,
  power-save and extended standby mode, and wakes the chip from them.
- Breaking: uses `microsim-core` 0.2.0.
>>>>>>> 734a3f9 (avr: Run the asynchronous Timer/Counter2 in the sleep modes)

## 0.1.0

The first release, with the AVR core and the ATmega328P, ATmega168P, ATmega32U4,
ATmega2560 and ATmega16U2.
