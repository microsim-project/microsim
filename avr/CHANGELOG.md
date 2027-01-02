# Changelog

What changes for users of `microsim-avr`.

## 0.3.0

Adds 66 ATtiny chips: those with the classic core, those with the reduced core,
and the tinyAVR 0-, 1- and 2-series. Completes the USART and the USB device of
the ATmegas, trims the RC oscillator, and models the silicon revisions of the
ATmega328P.

### Breaking changes

- The chips need the feature of their core, `classic` for the ATmega and ATtiny
  chips with the AVRe or AVRe+ core, `rc` for the ATtiny4, ATtiny5, ATtiny9,
  ATtiny10, ATtiny20, ATtiny40, ATtiny102 and ATtiny104, and `xt` for the
  tinyAVR 0-, 1- and 2-series. None is on by default.
- The noun comes first in the names of functions.
- Uses `microsim-core` 0.3.0, `microsim-desc` 0.3.0, `microsim-loader` 0.3.0 and
  `microsim-proto` 0.3.0.
- The name of a built chip, which its faults and findings show too, is its
  part's, such as `ATmega328P-PU`, not `ATmega328P`.
- The module `mega` is `chip`, and its trait `Mega` is `Avr`.
- `cpu::Config` has `long_jumps`, whether the core has JMP and CALL, and `sph`,
  whether the stack pointer has a high byte.
- Needs Rust 1.95 or later. It was 1.91.

### New chips with the classic core

- Adds the ATtiny13A, in `attiny13a`, with its port, external interrupts,
  EEPROM, Timer/Counter0, watchdog, ADC, analog comparator and self-programming.
  A write of its EEPROM below 1.9 V, which its errata say might fail, is a
  finding.
- Adds the ATtiny2313A and ATtiny4313, in `attiny2313a` and `attiny4313`, with
  their ports, external interrupts, EEPROM, Timer/Counter0 and 1, watchdog,
  USART, USI, analog comparator and self-programming.
- Adds the ATtiny24A, ATtiny44A and ATtiny84A, in `attiny24a`, `attiny44a` and
  `attiny84a`, with their ports, external interrupts, EEPROM, Timer/Counter0 and
  1, watchdog, ADC, analog comparator, USI and self-programming.
- Adds the ATtiny25, ATtiny45 and ATtiny85, in `attiny25`, `attiny45` and
  `attiny85`, with the same peripherals and the PLL that clocks their
  Timer/Counter1 with up to 64 MHz.
- `Config::revision` builds an ATtiny25, ATtiny45 or ATtiny85 as an older
  silicon revision, with its power-on reset and without BODS where that revision
  has none.
- Adds the ATtiny48 and ATtiny88, in `attiny48` and `attiny88`, with their ports
  and PORTCR, external interrupts, EEPROM, Timer/Counter0 and 1, watchdog, ADC,
  analog comparator, SPI, TWI with its high-speed mode, and self-programming.
- Adds the ATtiny261A, ATtiny461A and ATtiny861A, in `attiny261a`, `attiny461a`
  and `attiny861a`, with their ports, external interrupts, EEPROM, 16-bit
  Timer/Counter0 with its input capture, 10-bit Timer/Counter1 with its dead
  time and fault protection, PLL, watchdog, ADC, analog comparator, USI on
  either set of pins, and self-programming.
- Adds the ATtiny441 and ATtiny841, in `attiny441` and `attiny841`, with their
  ports and pull-ups in PUEx, external interrupts, EEPROM, Timer/Counter0, 1 and
  2 on the output compare pins that TOCPMCOE selects, watchdog, ADC with its
  differential channels, two analog comparators, SPI and two USARTs with start
  frame detection on the pins that REMAP selects, TWI slave, clock switching
  with CLKCR, configuration change protection, and self-programming.
- Adds the ATtiny828, in `attiny828`, with its ports and pull-ups in PUEx,
  external interrupts, EEPROM, Timer/Counter0 and 1 on the output compare pins
  that TOCPMCOE selects, watchdog, ADC with 28 channels, analog comparator, SPI,
  USART with start frame detection, TWI slave, configuration change protection,
  and self-programming with its boot loader section. A read of PD3 while the
  ultra low power oscillator is off, which its errata say is not reliable, is a
  finding.
- Adds the ATtiny1634, in `attiny1634`, with its ports and pull-ups in PUEx,
  external interrupts, EEPROM, Timer/Counter0 and 1, watchdog, ADC with 12
  channels, analog comparator, two USARTs with start frame detection, USI, TWI
  slave, clock switching with CLKSR, configuration change protection, and
  self-programming. A read of PB3 while the ultra low power oscillator is off,
  which its errata say is not reliable, is a finding.
- Adds the ATtiny87 and ATtiny167, in `attiny87` and `attiny167`, with their
  ports and PORTCR, external interrupts, EEPROM, Timer/Counter0, which can run
  asynchronously from XTAL1, Timer/Counter1 with the eight outputs of TCCR1D,
  watchdog, ADC with its differential channels, analog comparator, SPI, USI on
  either set of pins, LIN and UART controller, clock switching with CLKCSR, and
  self-programming. The erratum of the command that disables a clock source,
  which goes on until 0x80 is written to CLKCSR, is modelled. A change of the
  crystal oscillator's gain while the chip runs from it, which another erratum
  has CLKSELR do, is a finding.
- Adds the ATtiny43U, in `attiny43u`, with its ports, external interrupts,
  EEPROM, two 8-bit timers, watchdog, ADC with its channel for half of VBAT,
  analog comparator, USI and self-programming. Its boost converter is not
  modelled: VCC is supplied, and a command to the converter faults. So does a
  read of its status in ADCSRB, unless VBAT is held below the voltage at which
  it stops.

### New chips with the reduced core

- Adds the reduced core, AVRrc, as `ReducedCpu`, and the chips with it, the
  ATtiny4, ATtiny5, ATtiny9 and ATtiny10, in `attiny4`, `attiny5`, `attiny9` and
  `attiny10`, with their port, external interrupts, 16-bit Timer/Counter0,
  watchdog, analog comparator, VCC level monitor, clock switching with CLKMSR,
  configuration change protection, and the non-volatile memories in data memory.
  The ATtiny5 and ATtiny10 have their ADC of 8 bits too.
- Adds the ATtiny20, in `attiny20`, which has the reduced core too, with its two
  ports and pull-ups in PUEx, external interrupts, Timer/Counter0 and 1,
  watchdog, brown-out detector, ADC with 8 channels, analog comparator, SPI, TWI
  slave, clock switching with CLKMSR, configuration change protection, and the
  non-volatile memories in data memory.
- Adds the ATtiny40, in `attiny40`, which has the peripherals of the ATtiny20
  but for its Timer/Counter1, which counts in 8 or 16 bits without compare
  outputs, and an ADC with 12 channels, a third port and the RAM interface,
  RAMAR and RAMDR.
- Adds the ATtiny102 and ATtiny104, in `attiny102` and `attiny104`, which have
  the reduced core too, with their ports and pull-ups in PUEx, external
  interrupts, 16-bit Timer/Counter0 on the pins that REMAP selects, watchdog,
  USART with start frame detection, VCC level monitor, clock switching with
  CLKMSR, configuration change protection, ADC, analog comparator with its
  output, and the non-volatile memories in data memory with the serial number.
  Their self-programming faults.

### tinyAVR 0-, 1- and 2-series

- Adds the AVRxt core of the newer tinyAVR, in `xt`, with a bare machine to run
  programs on.
- Adds the tinyAVR 0- and 1-series: the ATtiny202, ATtiny204, ATtiny402,
  ATtiny404, ATtiny406, ATtiny804, ATtiny806, ATtiny807, ATtiny1604, ATtiny1606,
  ATtiny1607, ATtiny212, ATtiny214, ATtiny412, ATtiny414, ATtiny416, ATtiny417,
  ATtiny814, ATtiny816, ATtiny817, ATtiny1614, ATtiny1616, ATtiny1617,
  ATtiny3216 and ATtiny3217, each in a module of its name, with their ports,
  port multiplexer, clock, reset, sleep and interrupt controllers, brown-out
  detector with the voltage level monitor, watchdog, real-time counter with the
  periodic interrupt timer, event system, TCA0, TCBs, TCD0, USART, SPI, TWI,
  voltage references, ADCs, DACs, analog comparators, configurable custom logic,
  CRCSCAN, self-programming, EEPROM, user row, signature row and fuses. The
  peripheral touch controller and UPDI are not modelled.
- Adds the chips of the tinyAVR 2-series, the ATtiny424, ATtiny426, ATtiny427,
  ATtiny824, ATtiny826, ATtiny827, ATtiny1624, ATtiny1626, ATtiny1627,
  ATtiny3224, ATtiny3226 and ATtiny3227, each in a module of its name, with
  their peripherals, among them the differential 12-bit ADC and its amplifier.
  UPDI is not modelled.
- The ADC of the tinyAVR 0-, 1- and 2-series reads its temperature sensor, whose
  temperature `xt::chip::Config::temperature` gives, or the `Die` of a part
  built by name. The signature row has a calibration for it.

### ATmega328P

- The ATmega328P can be built as its silicon revisions A, B and D, with
  `Config::revision`, and is a D otherwise. The errata of DS80000855C are a
  `FindingKind::Erratum`: ACME set while MUX3 is, in all of them, TWCR written
  within 1 µs of TWDR by a slave transmitter in D, and Timer/Counter2 on a watch
  crystal in A and B, which do not run from one as system clock.
- The ATmega328P starts 19 cycles of its clock source after a reset, plus the
  time that SUT selects, as its errata sheet DS80000855C corrects the datasheet.
  It was 14, and 4 with the low-frequency crystal oscillator.

### USB device of the ATmega32U4 and the ATmega16U2

- The USB device of the ATmega32U4 and the ATmega16U2 has isochronous endpoints,
  with UNDERFI, OVERFI and STALLEDI for their errors. They faulted before.
- The USB device of the ATmega32U4 has low speed, LSM, also with the PLL on the
  RC oscillator. It faulted before.
- The USB device of the ATmega32U4 and the ATmega16U2 wakes its host as RMWKUP
  is set, with UPRSMI. It faulted before.
- The USB device of the ATmega32U4 and the ATmega16U2 does what measurements on
  an ATmega32U4 show, where the datasheets say nothing or contradict each other:
  - RMWKUP takes effect 2 ms after it is set, and the device then signals for
    4.36 ms. With FRZCLK set it waits for the clock. Set on a bus that is not
    suspended it does nothing, also at the next suspend.
  - Clearing OTGPADE leaves a device attached, so that `wakeupHost()` of
    Arduino's core works. The device detached before.
  - Reading UEDATX with no data in the bank gives 0 and is a
    `FindingKind::UndefinedRegister`. It faulted before.
  - With FRZCLK set, reading the endpoints' registers is no finding, and a write
    of UENUM is lost. It took effect before.
  - Setting KILLBK on a bank that is written but not handed over does nothing.
    It faulted before.
  - Setting KILLBK on an endpoint with two banks goes back to the killed bank,
    if the current one is empty.
  - In a sleep mode that stops the main clock the host's resume raises WAKEUPI
    and wakes the chip only with FRZCLK set. It did with FRZCLK clear too.

### USART

- The USART sends and receives all its asynchronous frame formats: 5 to 9 data
  bits, even and odd parity with UPE, and 1 or 2 stop bits. All but 8N1 faulted
  before. A new format in the middle of a frame is a fault.
- The USART has multi-processor mode, MPCM, which faulted before.
- The USART has synchronous mode, as a master that makes the clock on XCK and as
  a slave that takes it. It faulted before.
- The USART has master SPI mode, in all four data modes and both bit orders,
  with XCK as the clock. It faulted before.
- Disabling the USART's transmitter while it sends lets it finish, and TXD goes
  back to the port then. It faulted before.
- Disabling the USART's receiver loses the frame that is coming in, also if it
  is enabled again before the frame ends.

### Other changes

- Firmware can trim the RC oscillator with OSCCAL, along the datasheet's typical
  curve from the chip's own frequency at its calibration byte. The CPU's clock,
  the ATtiny85's PLL and the times of EEPROM and flash writes follow. A step of
  more than 2 % is a `FindingKind::ClockStep`, and a write that starts above 8.8
  MHz a `FindingKind::ClockFrequency`. A write that changed OSCCAL faulted
  before.
- A locked PLL is locked as the chip wakes from power-down or power-save mode.
  It took 1 ms to lock again before.
- A pin of the analog comparator without a known level is a finding only where
  the comparison is used: by a read of ACSR, the interrupt, an input capture or
  the ADC's trigger. It was one from reset on, also in a program that leaves the
  comparator alone.
- The ATmega32U4 has a unique serial number in its signature row, which
  `Config::unique_id` sets. Reading it faulted before.
- `Config::fuse` and `fuse_set` also set a whole fuse byte, by the names `LOW`,
  `HIGH` and `EXTENDED`, and `fuse_value` reads one.
- An ELF file with the signature section of avr-libc's `<avr/signature.h>`
  loads. Its bytes, which are the last first, were compared in the other order,
  so that it was refused.
- The faults of Timer/Counter2 name its registers with an n, such as TCCRnB, as
  they are those of the ATtiny87's and 167's Timer/Counter0 too.
- `Device::new` takes chips without a boot loader section, and eight more clock
  sources in `cksel`: `crystal`, `low_frequency_crystal_by_sut`, `pll`, `rc_4m`,
  `rc_4800k`, `rc_9600k`, `ulp`, and `attiny15`, which is refused as not
  modelled.

## 0.2.0

Connects the USB device of the ATmega32U4 and the ATmega16U2 to a host, adds the
ATmega32U4's ADC and the asynchronous Timer/Counter2, and hides the models of
the peripherals.

### Breaking changes

- The models of the peripherals, such as `timer8` and `usart`, are no longer
  public, nor are the modules of the chips' families, such as `atmega48`.
  `CHIPS` has the descriptions. `Device` and its `Error` are at the root of the
  crate, and of its fields `name` and `part` are public. `Eeprom` is in `mega`.
  The chips, their `Config`, `Mcu` and `Standalone`, and the core in `cpu` stay
  as they were.
- `Config::param`, `param_force` and `set_fuse` fail with
  `microsim_core::part::SetupError`, which was a `String`. For an unknown fuse
  or parameter it lists those there are.
- Uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

### USB device of the ATmega32U4 and the ATmega16U2

- The USB device attaches to its bus at the new pads `DP` and `DM`, with the
  pull-up on D+, where clearing DETACH faulted. With its 48 MHz clock from the
  PLL it hears resets, suspends, resumes and start-of-frame packets, and its
  control, bulk and interrupt endpoints take part in the host's transactions.
  With RSTCPU set, the end of a reset of the bus resets the chip but for its USB
  controller, and sets USBRF in MCUSR.
- The USB controller takes what LUFA's firmware does. UDADDR takes an address
  and ADDEN in one write, a write that leaves UDCON, UDINT or UDIEN as it is
  does nothing while USBE is clear, the device misses the bus while the PLL
  locks, and endpoints whose memory overlaps work until one overwrites the data
  of the other. Each faulted before. The ATmega16U2 now runs the Arduino Uno's
  USB to serial firmware.
- Selecting a USB endpoint and reading its registers, but for UEDATX, with
  FRZCLK set is a `FindingKind::UndefinedRegister`, as the Arduino Leonardo's
  boot loader does both. It faulted before. With the finding allowed, the
  ATmega32U4 runs that boot loader up to where it has written a page.
- Setting KILLBK on a USB endpoint with nothing written to it does nothing,
  where it faulted before.
- The USB controller can be left with its clock on, FRZCLK clear, in a sleep
  mode that stops the main clock. It hears nothing then but what sets WAKEUPI,
  and VBUS, which wake the chip. It faulted before.

### Sleep modes

- A timer that counts Tn can sleep in the modes that stop clkI/O. It sees Tn
  again as the chip wakes, and pulses that came and went meanwhile are a
  `FindingKind::PulseDuration`. It faulted before.
- The SPI as a slave can sleep in the modes that stop clkI/O. It holds its shift
  register, and the edges of SCK that it loses while it is selected are a
  `FindingKind::ClockStopped`. It faulted before.
- The TWI as a master at work in a sleep mode other than idle holds the bus
  until the chip wakes, and is a `FindingKind::ClockStopped`. It faulted before.
- ATmega32U4, ATmega168P and ATmega2560: another interrupt that wakes the chip
  while the TWI receives an address aborts that. It faulted before, and still
  does on the ATmega328P, whose datasheet does not say what happens.
- ATmega32U4 and ATmega16U2: power-down and power-save mode with the PLL enabled
  is a `FindingKind::ClockStopped`, as the datasheets have firmware disable it
  first. The PLL then locks again after the wake. It faulted before.
- An external clock on XTAL1 may change by up to 2 % while the chip runs, and in
  any way or stop during a reset. The chip carries on at the new clock's edges.
  Both faulted before. A chip whose reset ends without the clock reports that,
  and waits.
- ATmega8U2, ATmega16U2 and ATmega32U2: PC0, which is XTAL2, is the port's while
  the clock switch has the crystal oscillator off. It was the oscillator's
  whenever the fuses select a crystal, and the port's whenever they do not.
- ATmega32U4 and ATmega16U2: a sleep mode that stops the main clock with both
  clock sources of the clock switch enabled stops both. The one that is not
  selected shows in CLKSTA again after its own start-up time. It faulted before.

### Other peripherals

- ATmega32U4: has its ADC, but for the temperature sensor, whose voltage the
  datasheet does not give, and its analog comparator. They faulted before, and
  so stopped an Arduino sketch as it started.
- ATmega16U2: the signature row has the unique serial number, which
  `Config::unique_id` sets, and `mega::UNIQUE_ID` otherwise. Reading it faulted
  before.
- Timer/Counter2 counts asynchronously from TOSC1, with a watch crystal or, with
  EXCLK, a clock. Writes of its registers then wait for TOSC1, and ASSR has
  their busy flags. ASSR faulted before. It runs in ADC noise reduction,
  power-save and extended standby mode, and wakes the chip from them.
- USART: UCSRnC takes another frame format while the receiver and transmitter
  are off, and turning one on with it faults. The write faulted before.
- Watchdog: a write that enables it counts from the oscillator's next edge, a
  cycle of it later than before, unless a WDR came while it was stopped. A
  time-out resets the chip three cycles of the oscillator later. Both are as on
  an ATmega2560. The ATmega16U2's watchdog is as before.
- Watchdog: a write with WDCE set while the timed sequence is open changes the
  settings, and one with WDCE and WDE set starts the sequence again, as on an
  ATmega2560. They faulted before.
- ADC: ADIF and ADSC show the end of a conversion that ADSC starts 2 cycles
  after its last edge of the ADC's clock, as on an ATmega2560, and no longer 3.
  The interrupt is still requested at 3. The end of a single ended auto
  triggered one still shows at 3, and its interrupt is requested at 4, as in
  Microchip's core and on an ATmega2560.
- ADC: the first differential conversion after ADEN starts after a rise of
  CKADC2, as the later ones do, and so ends later than before.
- ADC: an auto triggered first differential conversion follows CKADC2, which the
  trigger does not reset, as on an ATmega2560. It was timed as one that ADSC
  starts before.

## 0.1.0

The first release, with the AVR core and the ATmega328P, ATmega168P, ATmega32U4,
ATmega2560 and ATmega16U2.
