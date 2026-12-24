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
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- Timer/Counter2 counts asynchronously from TOSC1, with a watch crystal or,
  with EXCLK, a clock. Writes of its registers then wait for TOSC1, and ASSR
  has their busy flags. ASSR faulted before.

## 0.1.0

The first release, with the AVR core and the ATmega328P, ATmega168P, ATmega32U4,
ATmega2560 and ATmega16U2.
