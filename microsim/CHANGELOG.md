# Changelog

What changes for users of `microsim`, whichever crate it comes from. The crates
that it re-exports have changelogs of their own, with the changes to their APIs.

## 0.2.0 (unreleased)

- Builds boards from board files, with `load`.
- Has the Arduino Uno R3 without its USB bridge and the Raspberry Pi Pico, as
  board files in `board::boards`.
- Has the ARMv8-M core of the Cortex-M33, as `arm::v8m`, without the Security
  Extension.
- Adds the STM32U545 with that core. It blinks a pin and
  echoes over a USART at up to 160 MHz. Only some of its peripherals have a
  model.
- Cortex-M4: runs the FPU's arithmetic, so firmware built for hard floats runs
  on the STM32F303. The Cortex-M33's still stops the run.
- MSP430FR2433: models the ADC, the RTC counter, the CRC module, the 32-bit
  hardware multiplier, the device descriptors, LPM3.5 and LPM4.5, the internal
  reference, the temperature sensor and the DCO's software trim.
- MSP430FR2433: can be built by part name, such as `MSP430FR2433IRGE`, and
  from a netlist.
- MSP430G2553 and MSP430FR2433: the watchdog and Timer_A count on across a
  change of their clock, where that faulted before.
- STM32F303: models the U(S)ARTs, the WWDG, the CRC, the DMAs, the basic
  timers, TIM1 to TIM4, TIM8, TIM15 to TIM17, SPI1 to SPI4, I2C1 to I2C3,
  DBGMCU and the RTC, and describes the pads' alternate functions.
- MSP430G2553 and MSP430FR2433: the serial ports go on with a new clock after
  a change of it between characters, and Timer_A's capture of ACLK and the
  MSP430FR2433's RTC counter across one, where that faulted before.
- MSP430G2553 and MSP430FR2433: a switch of MCLK's or SMCLK's source waits for
  the old clock's next edge, and then for one of the new clock, as the guides'
  synchronisation does. Before, the new clock counted from the write.
- STM32G071: TAMP_IN1 on PC13 no longer sets its flag as it is enabled at its
  active level.
- STM32G071: models the RTC's timestamp on RTC_TS and of tamper events.
- STM32G071: models the RTC's output TAMPALRM on RTC_OUT1 and RTC_OUT2.
- STM32G071: models the RTC's calibration output CALIB.
- STM32G071: models SYSCFG, with Fast-mode Plus and the IRTIM.
- AVR: the watchdog starts, and resets the chip, at the times an ATmega2560
  does, and takes writes with WDCE set.
- AVR: Timer/Counter2 counts asynchronously from a watch crystal or a clock
  on TOSC1, also in power-save mode, from which it wakes the chip.
- AVR: the ADC shows the end of a conversion a cycle sooner, and times the first
  differential conversion as an ATmega2560 does, also when a trigger starts
  it.
- AVR: the ATmega16U2 runs the Arduino Uno's USB to serial firmware, and its
  unique serial number can be set.
- AVR: the ATmega32U4 has its ADC and analog comparator, which Arduino sketches
  need to start.
- AVR: the ATmega32U4 runs the Arduino Leonardo's boot loader over USB, with
  `FindingKind::UndefinedRegister` allowed, up to where it has written a page.
- Peripherals that wait for their clock to change, such as timers and flash
  controllers, no longer miss it after firmware switches another peripheral's
  clock on or off.
- PY32F002A, PY32F002B and PY32F002B-C: a break of TIM1 turns its outputs off
  also while its clock is stopped, as in Stop mode.
- A component that is added to nets which are driven already, such as a chip on a
  supply that is switched on, changes their voltages and what is read from them
  at once. Before, that could wait for the next change on the board.
- Breaking: chips that drive connected nets out of step, as they may after a run
  that ended within an instruction of one, stop the next with a new
  `Fault::OutOfOrder`. It was a panic.
- Breaking: the RP2040 is built like the other chips, with
  `Standalone::new(Config::new(device(), &rom))`. `rp2040::standalone` and
  `rp2040::description` are gone.
- Breaking: the models of the peripherals of the STM8, MSP430, AVR, STM32 and
  PY32, such as `avr::usart` and `stm32::timer`, are no longer part of the API.
  The chips and the cores are.
- Breaking: every crate that this one re-exports is at 0.2.0, but for
  `microsim-netlist`.
- RP2040: models the SIO's integer divider, which the Pico SDK uses for C's `/`
  and `%`.
- RP2040: takes what the Pico SDK's start-up code writes to the XOSC, the clocks
  and the USB controller, where it faulted before.
- RP2040: the DMA sends and receives through the UARTs.
- RP2040: models the SIO's interpolators.
- RP2040: the DMA reads from flash.
- RP2040: software can raise interrupts 26 to 31, from which the Pico SDK runs its
  background tasks.
- RP2040: models the USB controller as a full-speed device. Firmware with the Pico
  SDK's `stdio_usb`, and so TinyUSB, is a serial port on a USB host.
- PY32: the comparators start and follow their inputs after the chip's own
  start-up times and propagation delays, between the datasheet's limits.
- PY32: the comparators take the ADC's temperature sensor as an input.
- STM32F303: runs on after an instruction that takes no cycles of its own, such as
  a store that follows a load. Before, the run stopped there as `Halted`, or
  skipped to the next event.
- STM32F303: a load or store takes a cycle more if its address uses the result of
  a 16-bit shift by a register.
- STM32F303: the HSI starts after the chip's own start-up time, 1 to 2 µs, and
  the PLL's lock time is a parameter, tLOCK.
- STM32F303: has the bit-band aliases of the SRAM and the peripherals.
- STM32F303: has the CCM SRAM, which only the core reaches.
- STM32F303: raises the FPU interrupt from FPSCR's flags and SYSCFG's FPU_IE.
- Adds the PY32F040. Of its peripherals, RCC, PWR, SYSCFG, DBG, the flash, the
  ports, EXTI, the DMA, the CRC, the watchdogs, the RTC, the timers, the LPTIM,
  the USARTs, the SPIs, the I2Cs, the ADC, the comparators, the operational
  amplifiers, the divider and the LCD controller have models.
- Adds the PY32F071 and the PY32F072, with the models of the PY32F040, of the
  third comparator and operational amplifier, of the DAC, of the CTC, of the USB
  device and of the PY32F072's CAN controller.
- A run that ends as `Stop::Halted` leaves every chip at the time it ended.
  Before, each stayed where it had stopped, and could run in the past in the
  next run.
- Firmware that is loaded into a chip starts afresh even if the chip waited for
  a peripheral, such as a flash controller, to answer.
- Parts no longer report a clock at exactly their maximum frequency, such as
  30 MHz, whose period is no whole number of picoseconds.
- A chip that is held in reset, or asleep with its clock stopped, no longer
  reports a speed grade finding for a clock of 0 Hz.
- ATmega32U4 and ATmega16U2: the USB device attaches to its bus, with the
  pull-up on D+, at the new pads `DP` and `DM`, and hears resets, suspends,
  resumes and start-of-frame packets. With RSTCPU set, a reset of the bus resets
  the chip. Its control, bulk and interrupt endpoints answer the host.
- The USB host has the serial port of a CDC-ACM device, as
  `devices::usb::cdc::AcmPort`.
- Models the CAN bus, as `proto::can`, with a node for the test bench, as
  `devices::can::CanNode`.
- Breaking: the enums of faults, findings and errors, such as `Fault`,
  `FindingKind` and `PartError`, and that of the causes of a reset, `Reset`, are
  `#[non_exhaustive]`, so a `match` on them needs an arm for the rest.
- Breaking: `Sim::run_to` and `Standalone::run_to` are called `advance_to`, as
  they always get to the given time, while `run_until` stops once nothing more
  can happen.
- Breaking: `Part` and `Standalone` have `pad("PB5")` and `pads()`, in place of
  `pin` and `pins`. A pin is one of the package now, such as `"19"`, as it was
  for `PartBuilder` already.
- Adds the STM32F411, with its clocks and clock outputs, GPIO ports, flash
  programming, SYSCFG, EXTI, TIM1 to TIM5, TIM9 to TIM11, the IWDG, the WWDG,
  the CRC, DBGMCU, the RTC, the ADC, USART1, USART2, USART6, SPI1 to SPI5, I2C1
  to I2C3, DMA1 and DMA2. Its other peripherals have no models yet.
- Breaking: what a test sets of a part, such as a parameter, a fuse or a
  revision, is refused with the new `SetupError` of `microsim-core`, which was a
  `String`. `PartError` has it in `error`, in place of the text `why`. Where a
  name is unknown, the message lists those the part has.
- `PartError` gives the error that it wraps as its `source`, and `PartBuilder` is
  `Debug`.
- A supply, such as that of `Sim::add_supply`, is set to a `Voltage` as well as
  to an `f64`.
- Breaking: `core::package::Package` is gone. A part that `board` places without
  a `Description` says how many pins it has instead.
- Breaking: a core takes the chip's interrupt lines as a `&Lines`, which holds
  lines 0 to 255, where it took a `u64`.
- PY32: models the clock security systems of the HSE and the LSE, with the NMI
  and the break of the timers, and the bypass of the LSE.
- The USB host has isochronous transactions, and takes the longer endpoint
  descriptors of audio devices.
- PY32F071 and PY32F072: the USB device has isochronous endpoints and DMA
  requests.
- PY32F040 and PY32F07x: the I2Cs have packet error checking, and I2C1 the SMBus
  mode.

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
