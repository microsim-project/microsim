# Changelog

What changes for users of `microsim-py32`.

## 0.3.0

Adds the PY32F021, PY32F031, PY32F032, PY32F040-E, PY32F071-E, PY32F072-E,
PY32L020 and PY32L090, and the time-triggered mode of the PY32F072's CAN
controller.

### Breaking changes

- Uses `microsim-arm` 0.3.0, `microsim-core` 0.3.0, `microsim-desc` 0.3.0,
  `microsim-proto` 0.3.0 and `microsim-stm32` 0.3.0.
- Needs Rust 1.95 or later. It was 1.91.

### New chips

- Adds the PY32F021, in `py32f021`, with the models of the PY32F031. It has no
  LCD controller, LSE, I2C2 or USART3. Selecting one of the pin functions that
  its datasheet has for I2C2 is a fault.
- Adds the PY32F031, in `py32f031`, with models of all its peripherals. Among
  them is a CORDIC unit for sines, arctangents and square roots, which the other
  chips lack. The documentation of the models says what differs from the other
  chips.
- Adds the PY32F032, in `py32f032`, in its versions A and B, whose parts are
  told apart by the `-B` at the end.
- Adds the PY32F040-E, in `py32f040_e`, with the models of the PY32F040. It has
  no revisions, and AN1034E's errata are not about it. The documentation of the
  models says what differs, such as the division of the timers' clock, the
  comparators' reference, the pins of the LCD's COMs and the trigger inputs of
  TIM15. Its CTC has no model.
- Adds the PY32F071-E and the PY32F072-E, in `py32f071_e` and `py32f072_e`, with
  the models of the PY32F07x and what the PY32F040-E's have of their own. OPA3
  is on another channel of the ADC and is a positive input of COMP3, whose
  negative input can be the comparators' divider, and the DAC's full scale is
  4095. AN1033E's errata are not about them.
- Adds the PY32L020, in `py32l020`, with the models of the PY32F002B-C. Its HSI
  runs at 24 and 48 MHz alone, and its ADC has no channel for VCC. Deep_stop
  mode is a fault while the watchdog, the LPTIM on the LSI, a comparator or the
  LSE's clock security system is on, as the manual does not say what they do.
- Adds the PY32L090, in `py32l090`, with models of all of its peripherals. The
  limits of Puya's application note AN1112 are findings.

### PY32F040 and PY32F07x

- PY32F072: The CAN controller has its time-triggered mode, with the time stamps
  of messages, and RBALL, which stores messages with errors. ROP and CES in
  CAN_TSNCR work.
- PY32F07x: The PLL triples 16 MHz too, which its manual requires for the USB
  device.
- PY32F07x: A request without data ends without DataEnd too, and sets SetupEnd.
  USB_INTRE ignores the enables of endpoints 6 and 7, which are not there, and
  INMAXP and OUTMAXP can be written as half-words.
- PY32F07x: The USB device works on a bus with both pull-downs of a host.
- PY32F07x: COMP3 holds its output while RCC has its clock off, with a finding.
  It was a fault.
- PY32F040, PY32F07x: At 1/6 duty the LCD controller drives SEG36 and SEG37, on
  the pins of COM7 and COM6. It was a fault to enable them.
- PY32F040, PY32F07x: RSTCAL in ADC_CR2 is no longer a fault, and reads as 0.
- PY32F040, PY32F07x: The fault for the ETR of TIM3, which AN1034E has disabled
  before version C, names it.

### Other changes

- The timers take a halfword write to every register, which the APB bridge
  copies into both halves of the word. The manuals of the PY32F002A, PY32F002B
  and PY32F002B-C do not say so, and there it is a fault if the other half of
  the register has bits. That includes a write to the reserved upper half, which
  worked before.
- A timer's register that holds 0 can be read without the timer's clock.
- A write that disables a channel of the DMA can change the other bits of
  DMA_CCRx.
- A hardware watchdog and LSECSSON in RCC_BDCR set LSION in RCC_CSR, and
  LSECSSON switches the LSI on. On the PY32F040 and the PY32F07x the LSI runs
  without LSION.
- An LPTIM on the LSI or the LSE that a test bench enables in the cycle in which
  RCC switches its clock on counts from then. It was done at once.
- PY32F030: A division of the HSI by HSIDIV is a finding on the parts marked
  "-E", such as the PY32F030K28T6-E, as AN1065 does not support it there.
- PY32F002B, PY32F002B-C: FLASHRST in RCC_AHBRSTR resets the flash's interface.
- FLASH_ACR takes its reserved bits as Puya's SVD has them too.
- `blueprint` takes the parts of the PY32F071 and the PY32F072, so that
  `microsim-registry` builds them by name.

## 0.2.0

Adds the PY32F040, the PY32F071 and the PY32F072, models the clock security
systems, and hides the models of the peripherals.

### Breaking changes

- The models of the peripherals, such as `timer` and `usart`, are no longer
  public, nor are `Family` and the chips' families in `f0`. `CHIPS` has the
  descriptions. The chips, their `Config`, `Mcu` and `Standalone` stay as they
  were.
- `Description` is that of `microsim-stm32` 0.2.0, of which `name` and `chip`
  are public.
- The methods of `Config` that set something of the chip, such as `param`, fail
  with `microsim_core::part::SetupError`, which was a `String`.
- Uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

### New chips

- Adds the PY32F040, in `py32f040`. Of its peripherals, RCC, PWR, SYSCFG, DBG,
  the flash, the ports, EXTI, the DMA, the CRC, the watchdogs, the RTC, the
  timers, the LPTIM, the USARTs, the SPIs, the I2Cs, the ADC, the comparators,
  the operational amplifiers, the divider and the LCD controller have models.
  The I2Cs have packet error checking, and I2C1 the SMBus mode, with its
  time-outs, SMBA, and the default, host and alert response addresses.
  `Config::revision` builds it as version `C`, which fixes three errata that
  Puya's application note AN1034E names, or as `pre-C`, as it is by default.
- Adds the PY32F071 and the PY32F072, in `py32f071` and `py32f072`, with the
  models of the PY32F040, of the third comparator and operational amplifier, of
  the DAC, of the CTC, which trims the HSI against a reference, of the USB
  device, and of the PY32F072's CAN controller, without its time-triggered mode.
  The USB device is on the pads PA11 and PA12, and has control, bulk, interrupt
  and isochronous endpoints, with their DMA requests.

### Other changes

- Models the clock security system of the HSE, RCC_CR's CSSON, which was a
  fault. As the HSE's clock stops, the chip goes on with the HSI, CSSF requests
  the NMI, and the timers break. A test stops a crystal by driving one of its
  pins.
- A crystal of the HSE that something on the board stops while the chip runs is
  a fault without CSSON. It went unnoticed before.
- Models the clock security system of the LSE, RCC_BDCR's LSECSSON, which was a
  fault. As the LSE's clock stops, the LSI takes over the system clock, and on
  the PY32F040 and the PY32F07x the RTC's too. A crystal of the LSE that
  something stops without LSECSSON is a fault. It went unnoticed before.
- Models the bypass of the LSE, RCC_BDCR's LSEBYP, which takes a clock of up to
  1 MHz on OSC32_IN.
- The comparators start, and follow their inputs, after this chip's tSTART,
  tSTART_SCALER, tstart_VREFCMP, tstart_VREFBUF and tD, parameters of the chip's
  description. They took the datasheet's typical tD and longest start-up times
  before, and a random chip now has values between the datasheet's limits.
  Reading COMP_OUT before the longest start-up time is a finding still.
- The comparators take the ADC's temperature sensor as an input, and follow the
  chip's temperature. It was a fault before.
- The start-up and sampling times that the ADC checks firmware against are
  parameters of the chip's description, with the same values.
- The USARTs take TE being cleared while they send an idle frame, and send
  another when it is set again. It was a fault before, which firmware that sends
  by DMA with Puya's HAL ran into.
- PY32F030, PY32F003 and PY32F002A: an SPI target with CPHA clear that sends
  again after it has run out of data, without SPE toggled, is an erratum
  finding, by AN1065 section 8.
- PY32F002A, PY32F002B and PY32F002B-C: a break of TIM1 turns its outputs off
  also while its clock is stopped, as in Stop mode.

## 0.1.0

The first release, with the PY32F030, PY32F003, PY32F002A, PY32F002B and
PY32F002B-C.
