# Changelog

What changes for users of `microsim-rp`.

## 0.3.0

Adds the RP2350, with Cortex-M33 and Hazard3 cores, and models more of the
RP2040: core 1, the ADC, the watchdog, the low-power states, the USB controller
as a host, and the contention of the bus. Much of the RP2040's timing is now as
measured on a chip, so firmware that counts cycles runs at another speed.

### Breaking changes

- Each chip needs its feature, `rp2040` or `rp2350`, and none is on by default.
  The RP2040 does not need `microsim-riscv`.
- Uses `microsim-arm` 0.3.0, `microsim-core` 0.3.0, `microsim-desc` 0.3.0,
  `microsim-loader` 0.3.0 and `microsim-proto` 0.3.0.
- RP2040: both cores run from reset, so a boot ROM of your own runs on both.
- Needs Rust 1.95 or later. It was 1.91.

### RP2350

- Adds the RP2350 with both of its cores, each a Cortex-M33 or a Hazard3, in
  `rp2350`. `Config::boot_arch` chooses the one that it starts with, by default
  the Cortex-M33, and the boot ROM switches to the other for a program that
  needs it. `Config::revision` chooses between A2, A3 and A4. With Raspberry
  Pi's boot ROM, whose image whoever builds the chip supplies, the chip starts a
  program of the Pico SDK from its flash. BOOTSEL stops the run. A peripheral
  without a model is a fault that names the register.
- RP2350: the Cortex-M33 has the coprocessors GPIOC, DCP and RCP, and its
  accesses are checked against what ACCESSCTRL holds after reset. Both cores run
  from reset, and the boot ROM has core 1 sleep until core 0 launches it. They
  have the FIFOs and doorbells between them, and interrupts of the pins and an
  NMI mask each. An RCP fault of one is an NMI of both. The SIO has the
  spinlocks, the interpolators, and the platform timer and software interrupts
  of RISC-V too. A write to one of its registers that releases a spinlock by
  erratum RP2350-E2 is a finding.
- RP2350: the SRAM, the boot RAM with its write-once bits and locks, the resets,
  the power-on state machine, the clock generators, the crystal, ring and
  low-power oscillators, the PLLs and the tick generators. Firmware brings the
  chip to 150 MHz from a crystal at XIN and XOUT. The watchdog resets the chip,
  and so does a low level on the pin RUN. SYSINFO has the chip's revision and
  package.
- RP2350: the GPIOs of both packages and the QSPI bank's pins, with the pads'
  isolation latches and the pins' interrupts. VOLTAGE_SELECT of both banks
  selects the input thresholds for 1.8 V. On an A2, an input that only its pad's
  pull-down is to bring back to low is a finding, by erratum RP2350-E9.
- RP2350: the QMI and the XIP cache read a flash on the QSPI bank's pins, as
  data or as code, and exchange bytes with it in direct mode.
- RP2350: POWMAN has the cause of the last reset, its scratch registers and the
  boot vector, and the always-on timer, which counts milliseconds of the
  low-power or the crystal oscillator, with its alarm.
- RP2350: models the clock gates of WAKE_EN and SLEEP_EN, the SLEEP state and
  the DORMANT state, from which a pin or the always-on timer wakes the chip. An
  access to a peripheral without its clock is a fault.
- RP2350: models the power states. Firmware powers the cores, the XIP memories
  and the halves of the SRAM down, and a pin or the alarm of the always-on timer
  powers the chip up again. The pads hold their levels in the meantime, and a
  memory loses what it holds.
- RP2350: models the power-on reset and the brown-out detector, which hold the
  chip in reset while DVDD is too low, and the settings of the core voltage
  regulator. Another output voltage is a fault.
- RP2350: TIMER0 and TIMER1 count ticks or the cycles of `clk_sys`, and raise
  their alarms. The PWM has its twelve slices, with both interrupts.
- RP2350: the UARTs send and receive on all their pins, so that `printf` of the
  Pico SDK works. The SPIs and the I2Cs are masters. The SPIs release TX between
  frames, as the RP2040's do not.
- RP2350: the USB controller is a full-speed device or a host as the RP2040's,
  without its errata. No host sees it before firmware clears PHY_ISO of
  MAIN_CTRL, and both lines are pulled down until then.
- RP2350: the ADC converts the pins of either package and its temperature
  sensor. `rp2350::Config::temperature`, or the `Die` that is the handle of a
  part built by name, gives the chip's temperature.
- RP2350: the DMA has its sixteen channels and four interrupts, with the modes
  in which a channel starts itself again or never ends, and addresses that step
  down or by two.
- RP2350: the three PIO blocks have all that is new over the RP2040's: IRQ flags
  and starts across the blocks, GPIOBASE, and the random access to the RX FIFOs
  among them.
- RP2350: the TRNG gives raw samples, and the SHA-256 accelerator digests what
  the core or the DMA writes to it. The OTP can be read, and holds what a blank
  device does.
- RP2350: the cycle counter of the Cortex-M33's DWT, CYCCNT.

### RP2040: cores, bus and DMA

- RP2040: models core 1, which runs from reset, as on the chip. The boot ROM has
  it sleep until core 0 launches it, as `multicore_launch_core1` of the Pico SDK
  does. It has its own CPUID, divider, interpolators and interrupts of
  IO_BANK0's pins, PROC1_INTE0 to PROC1_INTS3. The FIFOs between the cores are
  modelled with their interrupts, and the power-on state machine's FRCE_OFF
  resets core 1 alone. `Mcu::core` gives a core by its number, and `cpu` is core
  0.
- RP2040: the cores and the DMA wait for each other where they use the same port
  of the bus fabric, such as a bank of the SRAM, in the order measured on an
  RP2040 B1. Firmware runs slower where both cores or the DMA are at work.
- RP2040: BUSCTRL is modelled: the priorities of the bus masters, and the
  performance counters of the accesses to each port of the bus fabric and of the
  contested ones. Selecting a reserved event is a fault, and so is reading a
  count of the accesses to the flash after the flash chip was read. Before,
  every access to BUSCTRL was.
- RP2040: the XIP cache is 16 kB of SRAM at 0x15000000 while it is disabled,
  with the timing of an RP2040 B1. It was a fault. What the cache and the SRAM
  leave in the memory for each other is undefined, and reading it a fault.
- RP2040: a load or store of the SIO takes one cycle, as on the chip, and not
  two. Firmware that toggles pins or counts cycles there runs at another speed.
- RP2040: a load or store of a peripheral on the APB takes 4 or 5 cycles, as on
  the chip, and not two. A write at an alias for atomic access of a UART, an
  SPI, an I2C or the SSI takes two more. The DMA waits as long. Firmware that
  polls or counts cycles there runs slower.
- RP2040: a core takes four cycles longer to wake from WFI or WFE, unless it
  takes an interrupt, as on an RP2040 B1.
- RP2040: the SIO's divider has its results 8 cycles after the write of an
  operand, and not 9, so that a fixed delay of 8 cycles is enough.
- RP2040: a write at the alias for the atomic clear clears the flags it names of
  a register whose bits a write of 1 clears, such as the timer's INTR. Before,
  it cleared all the others instead. That was so for the timer, the PWM, the
  PIOs, the DMA, IO_BANK0 and the XOSC. An atomic XOR of such a flag clears it
  too, and an atomic set does nothing to it, as on an RP2040 B1.
- RP2040: a read at an alias for atomic access gives 0, as on an RP2040 B1. It
  was a fault.
- RP2040: a DMA transfer reads two cycles after it is issued, and not one, and
  writes four cycles after its trigger, and not one, as on an RP2040 B1. Up to
  five transfers of an unpaced channel are in flight at once. A channel paced by
  a FIFO writes six cycles after its trigger or after the FIFO makes room, and
  one paced by a timer a cycle later than without pacing. A channel still makes
  a transfer each cycle.
- RP2040: CTRL of each DMA channel resets to 0, as on an RP2040 B1, so that its
  CHAIN_TO names channel 0 and not the channel itself. Firmware that leaves it
  so starts channel 0 when another channel completes.
- RP2040: a DMA channel that starts with no transfers completes at once and
  chains, and a pacing timer that was not written yet never requests, as on an
  RP2040 B1. Both were faults.
- RP2040: a DMA channel that reads or writes the SIO gets a bus error, as on the
  chip, where only the processors reach the SIO. Before, the access worked.
- RP2040: models the DMA's sniffer, with SNIFF_CTRL and SNIFF_DATA: CRC-32,
  CRC-16-CCITT, parity and sum of what a channel reads. Before, a channel with
  SNIFF_EN ran without it, and every access to these registers was a fault.

### RP2040: clocks, power and reset

- RP2040: models the clock gates and the SLEEP state, which the Pico SDK's
  `low_power_sleep_until_irq` and its like use: a core can go to deep sleep, and
  WAKE_EN0 to SLEEP_EN1 say which peripherals have their clocks while the chip
  is awake or asleep. One without its clock stands still, and an access to it is
  a finding of the kind `ClockStopped`, or a fault for those that an RP2040 B1
  was not tried with. If the finding is allowed, a write is lost and a read
  gives the register or 0, as on the chip. Deep sleep and a cleared enable were
  faults. Waking in code that is in the SRAM, whose clock or the bus fabric's
  was off, is a finding of the kind `ClockStopped`, as the chip may then run a
  wrong instruction.
- RP2040: models the DORMANT state, which the Pico SDK's
  `low_power_dormant_until_gpio_pin_state` and its like use: DORMANT of the
  oscillator that the chip runs from stops all clocks, until an event of a pin
  in DORMANT_WAKE_INTE, an interrupt of an RTC on an external clock or a low RUN
  pin. The timer and the watchdog lose the time. The chip does not stop while a
  pin requests the wake already, as on an RP2040 B1. It was a fault, and so was
  every access to DORMANT_WAKE_INTF and DORMANT_WAKE_INTS.
- RP2040: firmware with embassy-rp can let go of a pin, which clears the pin's
  bits of DORMANT_WAKE_INTE0 to DORMANT_WAKE_INTE3. That was a fault.
- RP2040: models the brown-out detector and its register BOD. DVDD below the
  threshold resets the chip as at power-on, with the delays of the datasheet,
  which are parameters. Accessing BOD was a fault. The chip also stays in reset
  while DVDD is below the power-on threshold, and a power-on reset that is not
  the first takes the assertion delay of the block.
- RP2040: runs on an IOVDD of 1.8 V. VOLTAGE_SELECT of PADS_BANK0 and PADS_QSPI
  selects the input thresholds for it, bank by bank, and doing so on a higher
  IOVDD is a finding. With the default ones a pin that is not at a rail is a
  finding below 2.5 V. Before, the chip stopped at its RUN pin, and every access
  to these registers was a fault.
- RP2040: models the watchdog's counter, its reset of the chip by TRIGGER or as
  the counter reaches 0, REASON, and WDSEL of the power-on state machine and of
  RESETS. `watchdog_enable` and `watchdog_reboot` of the Pico SDK work. A
  watchdog reset that leaves the clock generators alone is a fault, but for one
  with nothing selected, after which the chip goes on. CTRL.TIME reads as 0, as
  on an RP2040 B1, whatever the datasheet says. Before, every access to these
  registers was a fault.
- RP2040: a peripheral that RESETS puts into reset stops at once. Before, its
  interrupt could stay requested, the UART sent the rest of its character, and
  after a short reset the first transfer of a UART, an SPI or an I2C could come
  late or be lost.
- RP2040: `rp2040::Config::revision` builds the chip as revision B0, B1 or B2,
  with that one's CHIP_ID and errata. On a B0 and a B1, aborting an endpoint of
  the USB device can have all of them send NAKs (RP2040-E2), and the device
  connects only once the bus was idle for 800 µs (RP2040-E5). Without it, the
  chip is of the revision that its boot ROM is of, where it always was a B2.
- RP2040: SYSINFO's CHIP_ID reads as 0x20002927, as the Pico SDK expects. It was
  0x20002926, at which a debug build of `rp2040_chip_version` stops.
- RP2040: a FREQ_RANGE of 0 enables the XOSC, and STARTUP takes a write of the
  value that it holds while the oscillator is enabled, which were faults. CTRL
  and STARTUP read as on the chip after reset, which were faults too. FREQ_RANGE
  of STATUS reads 1, and ENABLED is clear until STABLE is set, as on the chip.
- RP2040: CTRL of the ring oscillator reads 0xfffaa0 after reset, and BADWRITE
  is set, as on the chip.
- RP2040: a PLL can stop while `clk_rtc` is set to run from it, if the RTC does
  not need the clock. It was a fault.
- RP2040: the RTC's first second ends two cycles of `clk_rtc` after the RTC
  starts, as on the chip, and not a whole second. A LOAD takes three cycles and
  not two, takes the setup registers as they are then, and does not begin a new
  second.

### RP2040: peripherals

- RP2040: models the ADC, which converts the voltages of GPIO26 to GPIO29 and of
  the temperature sensor, once, free-running or in a round robin, with its FIFO,
  interrupt and DREQ_ADC. `rp2040::Config::temperature`, or the `Die` that is
  the handle of a part built by name, gives the chip's temperature. Before,
  touching the ADC was a fault. Its delays beyond the 96 cycles of a conversion
  are as on an RP2040 B1.
- RP2040: the USB controller can be a host. It pulls the lines down, tells of a
  full-speed or low-speed device that attaches or detaches, resets it for 50 ms
  as it attaches, sends it frames and resumes it after a suspend. It does the
  transfers that START_TRANS starts, with a finding if that comes too soon after
  the other bits, and polls the interrupt endpoints of INT_EP_CTRL. Low-speed
  devices behind a hub are a fault. Before, host mode was one.
- RP2040: the USB device's isochronous endpoints and its remote wakeup are
  modelled. They were faults.
- RP2040: a corrupted ACK hangs the USB controller until RESETS resets it, and
  is a finding of the kind `Erratum` (RP2040-E15). It was a fault.
- RP2040: setting AVAILABLE in a USB buffer control register together with the
  bits next to it, or less than a cycle of `clk_usb` after them, is a finding of
  the kind `SetupTime`, as the controller may see it first. The example in the
  datasheet does so. The Pico SDK's `stdio_usb` and TinyUSB as a device do not,
  but TinyUSB as a host does for all endpoints but a device's endpoint 0.
- RP2040: firmware with embassy-rp's USB device driver runs. The driver writes 0
  to the registers of the USB PHY, which can be written as long as no bit of
  USBPHY_DIRECT_OVERRIDE is set, and sets INT_EP_CTRL, which a device ignores.
  Both were faults.
- RP2040: a write of a PIO's CTRL takes effect a cycle later than it did, as on
  an RP2040 B1: a state machine first executes in the cycle after the write that
  enables it, and CLKDIV_RESTART takes the clock enable of its own cycle away. A
  stalled PUSH completes a cycle later after a read of the RX FIFO. An
  instruction written to SMx_INSTR does not wait for the clock divider.
- RP2040: a PIO's SET and MOV to the pins with INLINE_OUT_EN work, which were a
  fault. The enable bit holds for the MOV and not for the SET, as on an RP2040
  B1. As there, a disabled state machine goes on writing the pins with
  OUT_STICKY, and a stalled instruction side-sets again after one written to
  SMx_INSTR.
- RP2040: an instruction written to SMx_INSTR of a PIO block clears one that was
  written there before and has stalled, which was a fault.
- RP2040: a pin whose pad has its input disabled, as `adc_gpio_init` of the Pico
  SDK leaves it, reads as 0 in GPIO_IN and GPIO_HI_IN and is low to the
  peripherals and the interrupts, as on an RP2040 B1. It was a fault, and still
  is for an I2C. A high pin has a falling edge as its input is disabled, and a
  rising one as it is enabled.
- RP2040: a pin whose pad's input is enabled after PWM was selected as its
  function reaches the slice's B input. Before, the slice did not see it until
  IO_BANK0 was written or the pin of another function changed.

### Both chips

- GPIO_IN and GPIO_HI_IN read a pin as it was two cycles before, as on the chip,
  whose inputs have synchronisers. A pin that is read right after GPIO_OUT was
  written still has its old level.
- INTR and the status registers of the pins' interrupts show a change of a pin
  some cycles after it, as on an RP2040 B1. A load of INTR right after the store
  of GPIO_OUT still has the old level and no edge, and a write of INTR does not
  clear an edge that it does not show yet.
- The interrupts of the pins are requested a cycle later, and those of the PIO
  blocks and the DMA two cycles, as on an RP2040 B1. Those of the RP2350's DMA
  are one cycle later. One that a write of INTE or INTF causes takes a cycle
  less.
- A pin that was high as the chip lost its supply does not go high for a moment
  when the supply returns.
- An SPI's frame starts two cycles of `clk_peri` later after the write of SSPDR,
  as on an RP2040 B1. As there, CSn is high for half a bit between words with
  SPH 0, and not for a bit, TX goes low half a bit before CSn goes high, and SCK
  is low while the SPI is disabled, also with SPO 1. The RP2350 has the same
  controller.
- An SPI's frame starts with a pulse of the prescaler, which runs from the SPI's
  enabling, as on an RP2040 B1. With a CPSDVSR of more than 2 it can start
  later.
- A UART's character starts with a period of the baud rate generator, which runs
  freely, at least three cycles of `clk_peri` after the write of UARTDR, as on
  an RP2040 B1. It started at once. CTS, DSR, DCD and RI read as 1 in UARTFR,
  and not as 0.
- A division by zero, the signed one of 0x80000000 by -1, an addition of more
  than 24 bits to an interpolator's accumulator and a write to FIFO_ST that does
  not name its flags give what an RP2040 B1 gives. They were faults.
- Models the frequency counter of both chips, which the Pico SDK's
  `frequency_count_khz` uses. It was a fault. What a stopped clock gives, and
  how long a count takes, are as on an RP2040 B1.
- Models the resus circuit of both chips, which has the chip run from `clk_ref`
  if the PLL of its system clock stops, and its interrupt. It was a fault. The
  chip stands still for as long as an RP2040 B1 does.
- The ring oscillator can be disabled while nothing runs from it, which was a
  fault. A FREQ_RANGE of 0, which the Pico SDK's `rosc_restart` writes, is the
  LOW range, as on the chip. The MEDIUM and HIGH ranges are 1.22 and 1.64 times
  as fast as LOW, as measured, and not four thirds and two.
- A PLL takes 49 µs to lock, as on an RP2040 B1. LOCK is clear until then, and a
  clock from the PLL is a fault. It locked at once before. VCOPD does not stop a
  PLL that runs.
- The delay of the XOSC's STARTUP counts from when the crystal swings, if the
  crystal has a start-up time. One that is longer than the delay was a fault.
- The clocks can change while an alarm of the timer is armed, which then comes
  by the new ones. That was a fault.

## 0.2.0

Runs firmware built with the Pico SDK, also as a USB device, and builds the
RP2040 like the other chips, with `Standalone::new`.

- Breaking: `rp2040::Config::new` takes the part too, as in
  `Config::new(device(), &rom)`. `Standalone::new(config)` replaces
  `rp2040::standalone(config)`, and `rp2040::device()` or `CHIPS` replaces
  `rp2040::description()`.
- Breaking: `rp2040::Config::param` and `param_force` fail with
  `microsim_core::part::SetupError`, which was a `String`.
  `blueprint::blueprint` fails with `blueprint::Error`.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.
- `rp2040` has the names that the modules of the other chips have, `part`,
  `device`, `Mcu`, `Standalone`, `Stop` and `Param`, so that
  `use microsim_rp::rp2040::*` is all that a test needs.
- RP2040: models the USB controller as a full-speed device, with its DPSRAM.
  Host mode and isochronous endpoints are faults. USB_DP and USB_DM were not
  driven before. Firmware with the Pico SDK's `stdio_usb`, and so TinyUSB, is a
  serial port on a USB host.
- RP2040: models the SIO's integer divider, which the Pico SDK uses for C's `/`
  and `%`.
- RP2040: models the SIO's interpolators.
- RP2040: the DMA sends and receives through the UARTs, paced by their DREQs,
  and UARTDMACR has a model.
- RP2040: the DMA reads from flash through the XIP window, which was a fault
  unless the cache had the word. Until the flash answers, other accesses to it
  wait.
- RP2040: software can raise interrupts 26 to 31, which have no source. The Pico
  SDK runs its background tasks from them. Before, that did nothing.
- RP2040: takes what the Pico SDK's start-up code writes, where it faulted
  before. USBCTRL_REGS has TRANSCEIVER_PD of SIE_CTRL. An XOSC with an invalid
  ENABLE runs and sets BADWRITE, and one enabled before STARTUP is written
  counts its delay from that write. `clk_peri`, which has no divider, takes a
  divisor of 1.

## 0.1.0

The first release, with the RP2040.
