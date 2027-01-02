# Changelog

What changes for users of `microsim-lpc`.

## 0.1.0 (unreleased)

- LPC55S69: runs a plain image from the flash and the RAM on CPU0, a Cortex-M33
  with TrustZone, in Secure or in Non-secure state. Touching a peripheral
  without a model is a fault that names it and the register.
- LPC55S69: runs an image with a CRC, if the CRC is right, and on revision 1B sets
  TrustZone up by the preset at its end. A signed image and a plain one with a
  preset are faults.
- LPC55S69: CPU1, which SYSCON starts and stops, and the mailbox between the
  CPUs.
- LPC55S69: the secure AHB controller, whose rules decide which accesses of the
  CPUs, the DMAs, USB0 and the hash engine the memories and peripherals take.
  One that they refuse is a bus error, and a violation in its registers and
  interrupt. Its masks hide interrupts from CPU1 and pins from the GPIO. The
  locks of the CPUs' registers are faults.
- LPC55S69: SYSCON's clock enables and peripheral resets. Using a peripheral or a
  RAM is a fault while its clock is off or it is held in reset. A program starts
  with the clocks of all of the RAM but the USB's on, and that of ANACTRL.
- LPC55S69: the clocks of the internal oscillators, of the crystals and of the
  PLLs, the selection of the main clock and AHBCLKDIV. The frequencies of the
  internal ones are parameters. A system clock too fast for the flash's access
  time, the voltage of the DC-DC converter or the chip is a finding.
  `Config::pll_lock_fails` has the lock bits of the PLLs stay 0, as erratum
  PLL.1 describes.
- LPC55S69: the flash controller, which erases, programs and checks pages in the
  times of the data sheet, with its interrupts and the ECC log. A read of an
  erased page is a fault, as it is on the chip. The checksum and power-down
  commands are faults too.
- LPC55S69: the functions of the boot ROM that erase, program, read and verify the
  flash, which NXP's `fsl_iap.c` calls, for Secure programs on revision 1B. A
  call of another function is a fault that names it.
- LPC55S69: the protected flash region, with the pages of the CFPA, the CMPA and
  the key store, and the ROM's functions that read and write them. They can be
  loaded like firmware. A start copies a newer scratch page of the CFPA to the
  older of its other two. Settings there that change how the program starts are
  faults. `Config::uuid` sets the UUID.
- LPC55S69: SYSCON's software reset and the cause of the last reset, which the
  PMC shows. `Config::revision` builds the chip as silicon revision 0A or 1B, of
  which 0A runs at up to 100 MHz.
- LPC55S69: the pins of both ports, with IOCON and the GPIO. A function of a pin
  without a model is a fault. Reading a single pin whose digital input is off is a
  finding.
- LPC55S69: the selection of a Flexcomm interface's function, its function clock
  and its pins, and the USART in asynchronous mode, with its FIFOs and interrupts.
  The I2S, the synchronous, 32 kHz, LIN and RS-485 modes and autobaud are
  faults.
- LPC55S69: the Flexcomm interfaces as SPIs, master and slave, with their FIFOs,
  delays, stalls and interrupts, also the high-speed one. A clock above the limit
  of the data sheet and a MISO that changes too late are findings.
- LPC55S69: the Flexcomm interfaces as I2Cs, master and slave, up to Fast-mode
  Plus, with clock stretching, arbitration, the qualified address, the time-outs,
  the automatic operation and the interrupts. The monitor and High-speed mode are
  faults.
- LPC55S69: the pin interrupts and the pattern match of PINT, with the pins that
  INPUTMUX selects, and the group interrupts of GINT0 and GINT1.
- LPC55S69: the secure GPIO and the secure pin interrupts, for the pins of port
  0.
- LPC55S69: the CTIMERs, with their function clocks, matches, PWM and match
  outputs, captures and counter mode.
- LPC55S69: the SCTimer, as one counter of 32 bits or two of 16, with its
  events, states, outputs, captures, DMA requests and interrupt. Its inputs
  are pins, CTIMERs and the comparator. An input that floats is a finding, and
  so is one without INSYNC above 100 MHz. Input 7 and the clock modes 2 and 3
  are faults.
- LPC55S69: the DMAs, DMA0 and DMA1, with linked descriptors, bursts, priorities
  and chained channels, and the triggers by software, pin interrupts, CTIMERs,
  the SCTimer and the comparator. The FIFOs of the USARTs and SPIs and the
  data of the I2Cs request transfers. A trigger by the Hash-Crypt engine is a
  fault.
- LPC55S69: the ADC, with its calibration, sequences of commands, priorities,
  averages, compares, FIFOs and DMA requests, triggered by software, pin
  interrupts, CTIMERs, the SCTimer and the comparator. A trigger can abort the
  sequence of another and clear its FIFO. To restart that is a fault, as
  erratum ADC.1 says that it does not work. A conversion before the
  calibration, one without the 1 V reference and an input that IOCON does not
  connect are findings. The temperature sensor and the other triggers are
  faults. On revision 0A the analog switches of eight pins are inverted, and
  an offset calibration needs accesses to end, as erratum ADC.2 describes.
- LPC55S69: the comparator, with its voltage ladder, hysteresis, delays and
  interrupt. The CTIMERs can capture its output. Its filter is a fault. On
  revision 0A it has no hysteresis, as erratum CMP.1 describes.
- LPC55S69: the PLU, the programmable logic, with its LUTs, flip-flops and
  interrupt with the filter and the latch. Using an output that depends on an
  input without a clear level is a finding.
- LPC55S69: the CRC engine, with its three polynomials and the time that a
  calculation takes.
- LPC55S69: the hash and AES engine, HASHCRYPT, with SHA-1, SHA-256 and AES in
  the modes ECB, CBC and CTR, fed by the CPU, a DMA or its own bus master.
  On revision 0A a hidden key needs Secure privileged accesses, as erratum AES.1
  describes. ICB-AES, output by a DMA and the lock are faults.
- LPC55S69: the PUF, which wraps keys into key codes and unwraps them, also as
  hidden keys for AES. Its secret follows from the simulation's seed, so that a
  code is of use in every simulation with that seed. The format of the codes is
  not NXP's. A key store in the protected flash region has the boot start the
  PUF.
- LPC55S69: PRINCE, which encrypts pages of the flash as a program writes them and
  decrypts them as it reads them. A page that PRINCE does not decrypt with the key
  and the IV that it was encrypted with is a fault to read, and so is a plain page
  that it decrypts. An image that another tool has encrypted does not run.
- LPC55S69: the random number generator, whose numbers follow from the
  simulation's seed, with its chi squared test, which always passes.
- LPC55S69: USB0 as a full-speed device, with double buffering, isochronous
  endpoints, suspend, remote wake-up and the adjustment of the FRO to the clock
  of the host. A clock that is too far off and a change of the endpoint list
  during a packet are findings. The host controller and link power management are
  faults.
- LPC55S69: USB1 as a device at full speed, on USB1_DP, USB1_DM and USB1_VBUS,
  and its PHY, whose PLL makes its clock from the main crystal. High speed is
  not simulated.
- LPC55S69: the MRT, but for its one-shot stall mode.
- LPC55S69: the micro-tick timer, UTICK, with its captures.
- LPC55S69: the RTC, which counts on through a reset, with its alarm, wake-up
  timer, sub-second counter and backup registers. A write that takes it out of
  its reset and sets other bits at the same time is a finding.
- LPC55S69: the OS event timer, but for its capture by SEV.
- LPC55S69: the windowed watchdog, with its warning interrupt. Starting it without
  its clock is a finding.
- LPC55S69: the cycle counter of each CPU's DWT, CYCCNT.
- LPC55S69: the reference clock of each CPU's SysTick, which SYSTICKCLKSELn and
  SYSTICKCLKDIVn select.
- LPC55S69: RESETN, which resets the chip while it is low. A pulse that its filter
  may or may not take is a finding.
- LPC55S69: deep-sleep mode, which NXP's `POWER_EnterDeepSleep` enters through the
  boot ROM on revision 1B. Clocks stop but for the oscillators that the firmware
  excludes from the power-down, and an interrupt among the wake-up sources wakes
  the chip after the data sheet's 64 us. An MRT or an SCTimer that counts
  on entry is a finding. Going in with CPU1, a DMA or a USB device at work is a
  fault, and so is power-down mode.
- LPC55S69: deep power-down mode, which NXP's `POWER_EnterDeepPowerDown` enters the
  same way. The pins are let go and the RAMs that are not retained lose what they
  hold. The RTC, the OS event timer, a wake-up pin or RESETN wakes the chip, whose
  program starts 4.6 ms later. The PMC has what woke it, with erratum WAKEIO.1.
