# Changelog

What changes for users of `microsim`, as a summary of each crate that it
re-exports. The crates' own changelogs have the detail.

## 0.3.0 (unreleased)

- Each ARM architecture has a feature: `armv6m`, `armv7m` and `armv8m`. `arm`
  turns on all of them, as before.
- Each RISC-V core has a feature: `esp-rv`, `hazard3` and `qingke`. `riscv`
  turns on all of them.
- Breaking: the features of the chips turn on only the ARM architecture of their
  cores, no longer `arm`. Turn on `arm` too to use the other cores of
  `microsim::arm`.
- Breaking: the feature `py32` no longer turns on `stm32`. Turn on
  `stm32` or the feature of a series too to use `microsim::stm32`.
- Each series of the STM32 has a feature, which builds only its chips: `stm32c0`,
  `stm32f3`, `stm32f4`, `stm32g0` and `stm32u5`. `stm32` turns on all of them, as
  before.
- Needs Rust 1.95 or later. It was 1.91.
- core: Bump to 0.3.0.
- loader: Bump to 0.3.0.
- desc: Bump to 0.3.0.
- registry: Bump to 0.2.0, which builds the STM32F303xE, the STM32F411xE and the
  STM32U5s by their names.
- proto: Bump to 0.3.0.
- arm: Bump to 0.3.0.
- avr: Bump to 0.3.0. The feature `avr-classic` has only the chips with the
  classic core, `avr-rc` those and the ATtiny4, ATtiny5, ATtiny9, ATtiny10,
  ATtiny20, ATtiny40, ATtiny102 and ATtiny104, `avr-xt` only the tinyAVR
  0-, 1- and 2-series, and `avr` all of them.
- riscv: Bump to 0.3.0, which adds the QingKe V2A core of the CH32V003 and the
  ESP-RISC-V CPU of the ESP32-C3.
- stm8: Bump to 0.3.0.
- stm32: Bump to 0.3.0.
- py32: Bump to 0.3.0.
- ch32: New, at 0.1.0.
- msp430: Bump to 0.3.0.
- rp: Bump to 0.3.0, which adds the RP2350 with its two cores, each a Cortex-M33
  or a Hazard3, its memories, its clocks, its GPIOs, its UARTs, its SPIs, its
  I2Cs, its ADC, its timers, its PWM, its DMA, its PIO blocks, its USB
  controller and its external flash. The feature `rp2040` has only the RP2040, `rp2350` only the RP2350, and
  `rp` both.
- lpc: New, at 0.1.0.
- nrf: New, at 0.1.0.
- esp: New, at 0.1.0.
- wdc: Bump to 0.3.0.
- devices: Bump to 0.3.0.
- parts: Bump to 0.3.0.
- board: Bump to 0.3.0.

## 0.2.0

- core: Bumps to 0.2, which tells a chip's pads from its package's pins, so that
  `pad` replaces `pin`, renames `run_to` to `advance_to`, makes the errors of
  what a test sets typed, makes the enums of faults, findings and errors
  `#[non_exhaustive]`, removes `Package`, and gives chips up to 256 interrupt
  lines.
- desc: Bumps to 0.2, which describes ARMv8-M cores and the Cortex-M4's bit-band
  aliases.
- loader: Bumps to 0.2, which makes `LoadError` `#[non_exhaustive]`.
- registry: New at 0.1, with `part` and `registry`, which moved there from this
  crate and are re-exported. `PartError` is `#[non_exhaustive]` and has a typed
  `error` in place of the text `why`.
- arm: Bumps to 0.2, which adds the ARMv8-M core of the Cortex-M33, and runs the
  floating-point arithmetic of the Cortex-M4.
- stm32: Bumps to 0.2, which adds the STM32F411 and the STM32U545, models most
  of the STM32F303's peripherals, brings the STM32G071 closer to the hardware,
  and hides the models of the peripherals.
- py32: Bumps to 0.2, which adds the PY32F040, the PY32F071 and the PY32F072,
  models the clock security systems, and hides the models of the peripherals.
- rp: Bumps to 0.2, which runs firmware built with the Pico SDK, also as a USB
  device, and builds the RP2040 like the other chips, with `Standalone::new`.
- avr: Bumps to 0.2, which connects the USB device of the ATmega32U4 and the
  ATmega16U2 to a host, adds the ATmega32U4's ADC and the asynchronous
  Timer/Counter2, and hides the models of the peripherals.
- stm8: Bumps to 0.2, which hides the models of the peripherals, and makes the
  errors of what a test sets typed.
- msp430: Bumps to 0.2, which models the MSP430FR2433's ADC, RTC counter,
  hardware multiplier and lowest power modes, builds it by part name, makes the
  MSP430G2553's comparator references ratios of VCC, and hides the models of the
  peripherals.
- riscv: Bumps to 0.2, for core 0.2.
- wdc: Bumps to 0.2, for core 0.2.
- parts: Bumps to 0.2, which has the pins of a part in its `Description`, in
  place of a `Package`.
- devices: Bumps to 0.2, which adds a CAN node, and a USB serial port and
  isochronous transactions to the USB host.
- proto: Bumps to 0.2, which adds the CAN bus and isochronous USB transactions.
- board: Bumps to 0.2, which builds boards from board files, with `load`, and
  has those of the Arduino Uno R3 without its USB bridge and of the Raspberry Pi
  Pico.

## 0.1.0

The first release.

- Runs ELF firmware on simulated chips:
  - STM32: STM32C031, STM32G071 and STM32F303
  - PY32: PY32F030, PY32F003, PY32F002A, PY32F002B and PY32F002B-C
  - Raspberry Pi: RP2040
  - AVR: ATmega328P, ATmega168P, ATmega32U4, ATmega2560 and ATmega16U2
  - STM8: STM8S003, STM8S103, STM8S105 and STM8S207
  - MSP430: MSP430G2553 and MSP430FR2433
- Has the W65C02S with a board around it, and the RP2350's Hazard3 core.
- Models parts around the chip: logic, memories, I/O expanders, a real-time
  clock and a thermometer among them.
- Builds boards from the netlists that KiCad exports.
- Talks to the firmware over a serial port or as a USB host.
- Writes waveforms as VCD.
