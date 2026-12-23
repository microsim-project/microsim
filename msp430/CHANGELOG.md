# Changelog

What changes for users of `microsim-msp430`.

## 0.2.0 (unreleased)

- MSP430FR2433: models the ADC, the RTC counter, the CRC module, the 32-bit
  hardware multiplier, the device descriptors, LPM3.5 and LPM4.5. Firmware that
  used them faulted before.
- `Config::descriptors` gives the MSP430FR2433 the values of its descriptors
  that differ from unit to unit.
- MSP430G2553: tREFON, tSensor(sample) and tVMID(sample) are parameters of the
  chip's description. The reference on VREF+ settles after this chip's tREFON,
  and a conversion against it faults within the longest.
- MSP430FR2433: models PMMCTL2's internal 1.5-V reference and the temperature
  sensor, on the ADC's channels 13 and 12 and as VR+ with ADCSREFx = 001b.
  tSETTLE(REF), VREF(1.5V) and tSENSOR(sample) are parameters of the chip's
  description. `fr2xx::chip::Config::temperature` sets the temperature the
  sensor reads.
- Breaking: `adc10::Params` has new fields.
- Breaking: `fr2xx::adc::new` and `fr2xx::pmm::Pmm::new` take another
  parameter.
- Breaking: `fr2xx::sys::Sys::new` and `fr2xx::reset::new` take another
  parameter, and `fr2xx::sys::Shared` has new fields.
- Breaking: uses `microsim-core` 0.2.0.

## 0.1.0

The first release, with the MSP430 core, the MSP430G2553 and the MSP430FR2433.
