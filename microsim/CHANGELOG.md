# Changelog

What changes for users of `microsim`, as a summary of each crate that it
re-exports. The crates' own changelogs have the detail.

## 0.3.0

Adds the RP2350, the nRF52840, the LPC55S69, the ESP32-C3, the CH32V003, 66
ATtinys, seven STM32U5s and eight PY32s, and lets a build have only the chips
that it needs.

- Breaking: the noun comes first in the names of functions, in all crates.
- Breaking: the features of the chips turn on only the ARM architecture of their
  cores, no longer `arm`. Turn on `arm` too to use the other cores of
  `microsim::arm`.
- Breaking: the feature `py32` no longer turns on `stm32`. Turn on `stm32` or
  the feature of a series too to use `microsim::stm32`.
- The new chips have the features `ch32`, `esp`, `lpc` and `nrf`. The ESP32-C3
  has `esp32c3` too, which `esp` turns on.
- There are features for parts of a family, which that of the family turns on,
  as before:
  - `stm32`: `stm32c0`, `stm32f3`, `stm32f4`, `stm32g0` and `stm32u5`.
  - `avr`: `avr-classic`, `avr-rc` and `avr-xt`. `avr-rc` turns on
    `avr-classic`.
  - `rp`: `rp2040` and `rp2350`.
  - `arm`: `armv6m`, `armv7m` and `armv8m`.
  - `riscv`: `esp-rv`, `hazard3` and `qingke`.
- Needs Rust 1.95 or later. It was 1.91.
- core: Bumps to 0.3, which lets two cores share a chip, gives accesses rights,
  as TrustZone and memory protection need them, adds wait states and a crossbar
  between bus masters, and adds the air that radios share.
- desc: Bumps to 0.3, which describes RISC-V cores and the reduced and the newer
  AVR cores, and has every chip name its documents and symbols.
- loader: Bumps to 0.3, which reads the sections of an ELF file.
- registry: Bumps to 0.2, which builds the new chips, the STM32F303xE and the
  STM32F411xE by the names of their parts.
- arm: Bumps to 0.3, which completes the ARMv8-M core with the MPU, TrustZone,
  FPv5-SP and coprocessors, lets two cores share a chip, models wait states, and
  brings the cycles of the ARMv6-M and ARMv7-M cores closer to the hardware.
- riscv: Bumps to 0.3, which adds the QingKe V2A core of the CH32V003 and the
  ESP-RISC-V CPU of the ESP32-C3.
- stm32: Bumps to 0.3, which adds the STM32U535, STM32U575, STM32U585,
  STM32U595, STM32U599, STM32U5A5 and STM32U5A9, models nearly all peripherals
  of the STM32U545, its low-power modes and TrustZone, and brings the STM32F411
  closer to the hardware. The pin BOOT0 of the STM32F303 and the STM32F411 has
  to be wired.
- py32: Bumps to 0.3, which adds the PY32F021, PY32F031, PY32F032, PY32F040-E,
  PY32F071-E, PY32F072-E, PY32L020 and PY32L090.
- rp: Bumps to 0.3, which adds the RP2350, with Cortex-M33 and Hazard3 cores,
  and models the RP2040's core 1, ADC, watchdog, low-power states, USB
  controller as a host and contention of the bus. Much of the RP2040's timing is
  now as measured on a chip.
- avr: Bumps to 0.3, which adds 66 ATtinys, from the ATtiny4 to the ATtiny3227,
  completes the USART and the USB device of the ATmegas, trims the RC
  oscillator, and models the silicon revisions of the ATmega328P.
- ch32: New at 0.1, with the CH32V003.
- esp: New at 0.1, with the ESP32-C3, but for its radio.
- lpc: New at 0.1, with the LPC55S69.
- nrf: New at 0.1, with the nRF52840.
- stm8: Bumps to 0.3, which corrects the core where it differs from an
  STM8S103F3, and builds the STM8S105 and STM8S207 in 32-pin packages.
- msp430: Bumps to 0.3, which counts external clocks as they come at the pins,
  and models the pin oscillator of the MSP430G2553 and the 1.2 V reference
  output of the MSP430FR2433.
- wdc: Bumps to 0.3, for core 0.3.
- parts: Bumps to 0.3, which adds serial and parallel memories, an SD card, a
  display, audio parts and a USB keyboard, and has the W25Q16JV program and
  erase its memory.
- devices: Bumps to 0.3, which adds low and high speed and mass storage to the
  USB host, CAN FD, a debug probe for the CH32V003, a matrix of LEDs and a
  radio.
- proto: Bumps to 0.3, which adds low and high speed to USB, CAN FD, I²S and
  TDM.
- board: Bumps to 0.3, which ships five more boards, and has the keys of board
  files in the singular.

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
