# Changelog

What changes for users of `microsim-stm32`.

## 0.3.0

Adds the STM32U535, STM32U575, STM32U585, STM32U595, STM32U599, STM32U5A5 and
STM32U5A9, models nearly all peripherals of the STM32U545, its low-power modes
and TrustZone, brings the STM32F411 closer to the hardware, and gives each
series a feature.

### Breaking changes

- Each series needs its feature, and none is on by default: `stm32c0`,
  `stm32f3`, `stm32f4`, `stm32g0` or `stm32u5`. `full` turns on all of them.
  Without `stm32u5`, the crate does not depend on those that only its models
  use, such as those for the AES and the PKA. `Mcu` and `Standalone` at the root
  are there with `stm32c0` or `stm32g0`, whose chips they are for.
- The noun comes first in the names of functions.
- STM32F303 and STM32F411: the pin BOOT0 selects what the chip boots from, and
  has to be wired, to ground for the main flash, such as with
  `Standalone::wired`. An open one is a finding at each reset, as the chips have
  no pull on it. With BOOT0 high, the chip boots from the SRAM if PB2 is high on
  the STM32F411 or the option nBOOT1 is 0 on the STM32F303. Otherwise it is a
  fault, as the system memory has no model. MEM_MODE reads what the chip booted
  from.
- Uses `microsim-arm` 0.3.0, `microsim-core` 0.3.0, `microsim-desc` 0.3.0 and
  `microsim-loader` 0.3.0.
- Needs Rust 1.95 or later. It was 1.91.

### New chips

- Adds the STM32U535, in `stm32u535`: the STM32U545 without the AES, the SAES,
  the PKA and OTFDEC1, with 128, 256 or 512 KiB of flash. What the entries below
  say of the STM32U545 holds for it, but for those of these peripherals and of
  the SHSI.
- Adds the STM32U575 and the STM32U585, in `stm32u575` and `stm32u585`, in all
  packages of the datasheets, with up to 2 MiB of flash and SRAM3, and as
  revision X, W or U. What the entries below say of the STM32U545 holds for the
  STM32U585, and for the STM32U575 as for the STM32U535. Both have USART2, COMP2
  with the window comparator, OPAMP2, SAI2, SDMMC2, OCTOSPI2, the ports F and I
  and four more filters in MDF1. UCPD1 is a fault.
- Adds the STM32U595 and the STM32U5A5, in `stm32u595` and `stm32u5a5`, in all
  packages of the datasheets, with up to 4 MiB of flash and 2.5 MiB of SRAM, and
  as revision X or W. What the entries below say of the STM32U575 and STM32U585
  holds for them, with the limits and delays of their own datasheets. Besides,
  they have SRAM5, USART6, I2C5, I2C6, a DCACHE1 of four ways, and a finding for
  a change of HCLK by more than 80 MHz at once in voltage range 1. ADC2 runs by
  itself or with ADC1 in a dual mode: simultaneous, interleaved or with
  alternate triggers, and with ADC12_CDR for the DMA. The OTG_HS is a device at
  high or full speed, or a host at high, full or low speed, with its PHY,
  supply, clocks and DMA. Split transactions and the thresholds of the DMA are a
  fault.
- Adds the STM32U599 and the STM32U5A9, in `stm32u599` and `stm32u5a9`, in all
  packages of the datasheets: the STM32U595 and STM32U5A5 with peripherals for a
  display. What the entries below say of the STM32U575 and STM32U585 holds for
  them too. The DSI and the GPU2D with DCACHE2 are a fault.

### STM32U599 and STM32U5A9

- STM32U599 and STM32U5A9: the GFXMMU has a model, in `gfxmmu`: its four virtual
  buffers, the look-up table and the interrupts, for the core, the DMA2D and the
  other bus masters that reach it. Its cache is a fault where it would give
  something else than the memory has.
- STM32U599 and STM32U5A9: the LTDC has a model, in `ltdc`: two layers in every
  pixel format, with their windows, CLUTs, colour keys and blending, on the 28
  lines to an RGB panel. Dithering is a fault. LCD_CLK above the limit of the
  datasheet is a finding. Its line flag triggers the GPDMA.
- STM32U599 and STM32U5A9: PWR_CR2's GPRAMPDS has the GFXMMU lose its look-up
  table and the LTDC its CLUTs in Stop mode.
- STM32U599 and STM32U5A9: the HSPI has a model, in `octospi::hspi`. It is an
  OCTOSPI with data on up to 16 lines for the memories of AP Memory, a FIFO of
  64 bytes, and a CLK of up to 160 MHz, which may be the kernel clock itself. 16
  lines at single transfer rate, and a read at double transfer rate without DQS,
  are a fault.

### STM32U575 and STM32U585

- STM32U575 and STM32U585: the OTG_FS has a model as a device, in `otg`, with
  all endpoints, suspend and wakeup, the sessions of VBUS, and its SOF as a
  trigger of TIM2. It is also a host of a full-speed or low-speed device, with
  all channels and types of transfer, suspend, resume and remote wakeup. Hubs,
  HNP and SRP are a fault.
- STM32U575 and STM32U585: the FSMC has a model, in `fsmc`. It reads and writes
  SRAM, PSRAM and NOR flash in the asynchronous modes, with the times of its
  registers at the pins, its write FIFO and NWAIT, and PSRAM and NOR flash in
  the synchronous ones, with FMC_CLK and the chip select counter. Its NAND flash
  controller has the wait feature, the ECC and the interrupt. NAND flash next to
  a memory on NE1 or NE2 is a fault.
- STM32U575 and STM32U585: the DMA2D has a model, in `dma2d`. It fills and
  copies areas of memory, converts the format of their pixels, with the CLUTs,
  and blends two images. PWR_CR2's DMA2DRAMPDS loses the CLUTs in Stop mode.
- STM32U575 and STM32U585: the OCTOSPIM has a model, in `octospim`. It puts the
  signals of both OCTOSPIs on its two ports, or has them share a bus in
  multiplexed mode, where MAXTRAN and REFRESH end a command for the other one.
- STM32U575 and STM32U585: a block of an SAI can take the clocks of the other
  SAI, with SYNCOUT and SYNCIN in SAI_GCR and SYNCEN at 10.
- STM32U575 and STM32U585: the SPIs, the SAIs, the SDMMCs, the DCMI, the PSSI,
  MDF1 and ADF1 have the limits and delays of these chips' datasheets, where
  they differ from the STM32U545's.
- STM32U575 and STM32U585: a comparator or an OPAMP with ANASWVDD clear or
  BOOSTEN set is no finding any more, as only the STM32U535 and STM32U545 have
  that erratum. It is one with VDDA below 2.4 V and both clear.

### STM32U5: core, memories and security

- STM32U5: a chip built by its name has a `Die`, which sets the temperature that
  its sensor measures.
- STM32U545: the core runs the FPU's arithmetic, which stopped the run before,
  and SYSCFG requests the FPU interrupt, IRQ 95, while one of FPSCR's flags that
  SYSCFG_FPUIMR enables is set.
- STM32U545: the MPU can be enabled, and stopped the run before. The ICACHE does
  not hear the attributes of its regions, which only matter to the time of an
  access.
- STM32U545: firmware programs the flash by quad-word and by burst, and erases
  pages, banks and all of it, in the times of the datasheet. The core reads one
  bank while the other is busy.
- STM32U545: firmware programs the option bytes, which OBL_LAUNCH loads with a
  reset. Pages can be under write protection, the readout protection can be
  raised, and IWDG_SW selects the hardware watchdog. Another option is a fault
  as it is programmed. The OTP area takes each quad-word once, and a bank can
  power down, from which an access wakes it.
- STM32U545: FLASH_ECCR reads as without an ECC error, and keeps ECCIE.
- STM32U545: the backup SRAM, which takes writes with DBP set. A backup domain
  reset erases it, and Standby keeps it with PWR_BDCR1's BREN or PWR_CR1's RRSB1
  or RRSB2. With BREN set, LPMS selects Standby where it would select Shutdown.
- STM32U545: RAMCFG erases the SRAMs with SRAMER, protects the pages of SRAM2
  from writes, and has the ECC of SRAM2 and the backup SRAM with its interrupt,
  its NMI and, with SYSCFG_CFGR2's SPL, the break of the timers. SRAM2 has its
  ECC on a chip built with the option `SRAM2_ECC` at 0.
- STM32U545: the system memory has TS_CAL1, TS_CAL2 and VREFINT_CAL.
- STM32U545: the option TZEN, which a test sets with `Config::option`, turns
  TrustZone on. The core starts in Secure state at SECBOOTADD0, the memories and
  peripherals have their secure aliases, and the flash has its secure pages, by
  watermark and by block, hide protection, BOOT_LOCK and the registers and the
  interrupt of secure code. The delay blocks take Secure and privileged accesses
  alone.
- STM32U545: RCC, PWR, SYSCFG, EXTI and the GPIO ports hide their secure bits
  from Non-secure code with TrustZone on, by their SECCFGR and by what else is
  secure, and RCC requests RCC_S for its secure ready flags. A secure peripheral
  has no connection to a pin that is not secure, and an ADC, COMP1 or OPAMP1
  that is not secure has none to a secure pin, which is a fault.
- STM32U545: RCC_PRIVCFGR, PWR_PRIVCFGR and EXTI_PRIVCFGR1 hide bits from
  unprivileged code, where they were a fault, and SYSCFG_FPUIMR and
  SYSCFG_CNSLCKR read as 0 to it and ignore its writes.
- STM32U545: the channels of the DMAs, the functions of the RTC, the registers,
  the counter and the backup registers of TAMP, the lines of LPGPIO1, OTFDEC1
  and the freeze bits of DBGMCU can be secure with TrustZone on. The RTC
  requests RTC_S for its secure functions. The SAES keeps a protected key from
  the other security state, and has a DHUK for each.
- STM32U545: RTC_PRIVCFGR, TAMP_PRIVCFGR, OTFDEC_PRIVCFGR and PRIVCFGR of the
  DMAs work, where they were a fault. A privileged channel makes privileged
  accesses, and CxLBAR takes writes of privileged code alone.
- STM32U545: the GTZC, with TrustZone on or off. Its TZSCs close peripherals,
  the memory of OCTOSPI1 and the backup SRAM to Non-secure or unprivileged
  accesses, its MPCBBs close blocks of the SRAMs, and its TZICs keep the illegal
  accesses and raise their interrupt. SDMMC1's DMA has the rights of SDMMC1. An
  illegal access while the TZIC has no clock is a fault.
- STM32U545: the accesses of a DMA's channel are unprivileged without PRIVx, so
  memory that the GTZC or the flash keeps for privileged code reads as 0 to it.
- STM32U545: FLASH_PRIVBB1R1, FLASH_PRIVBB2R1 and FLASH_PRIVCFGR close pages and
  the flash's registers to unprivileged code, where they were a fault.

### STM32U5: power, clocks and reset

- STM32U545: deep sleep is Stop 0 to Stop 3, by PWR_CR1's LPMS, where it stopped
  the run before. The lines of EXTI wake the chip, and so does the RTC with
  RTCAPBAMEN set in RCC_SRDAMR, on MSIS or the HSI16. PWR_CR3's FSTEN is kept.
  From Stop 3, only the interrupt PWR_S3WU wakes the chip.
- STM32U545: PWR_CR2 switches the pages of SRAM1 and SRAM2, and SRAM4, off in
  Stop mode, and FLASHFWU and SRAM4FWU shorten the wake-up.
- STM32U545: LPMS selects Standby and Shutdown too. Standby keeps the pages of
  SRAM2 that RRSB1 and RRSB2 select, and the chip runs on the ranges of
  RCC_CSR's MSISSRANGE and MSIKSRANGE after it. The wake-up events, the RTC
  through WKUP7, a reset and, from Standby, the IWDG end them.
- STM32U545: PWR has the wake-up events WKUP1 to WKUP8, from their pins and the
  RTC, and the pulls of PWR_PUCRx and PWR_PDCRx, which act while PWR_APCR's APC
  is set.
- STM32U545: PWR has the PVD, on VDD or the pin PVD_IN. Its output and those of
  the monitors of VDDUSB and VDDA have their EXTI lines, with the vector
  PVD_PVM, and wake the chip from Stop 0 to Stop 2. PVDL in SYSCFG_CFGR2 makes
  the PVD a break of the timers.
- STM32U545: RCC has PLL2 and PLL3, and the fractional factors of all three
  PLLs, the HSI48 and the SHSI.
- STM32U545: RCC has its clock outputs, MCO on PA8 with MCOSEL and MCOPRE, and
  LSCO on PA2, which goes on in the low-power modes.
- STM32U545: The LSE may be bypassed, a clock on OSC32_IN, and takes its glitch
  filter's bit. LSIPREDIV divides the LSI by 128.
- STM32U545: The MSI has its PLL mode, in which the LSE calibrates it, with
  MSIPLLEN, and takes its bias mode's bit.
- STM32U545: RCC_ICSCR2 and RCC_ICSCR3 trim the MSI and the HSI16, by the steps
  of the parameters `TRIM(MSI)` and `TRIM(HSI16)`.
- STM32U545: RCC_CFGR2 and RCC_CFGR3 take the bits that switch off the clock of
  a bus, while no peripheral on it is enabled.
- STM32U545: RCC has the clock security system on the HSE (RCC_CR's CSSON). A
  failure requests the NMI, and is a break of TIM1, TIM8 and TIM15 to TIM17.
  Without it, an HSE crystal that something on the board stops is a fault, which
  RCC did not notice before.
- STM32U545: RCC has the clock security system on the LSE (RCC_BDCR's LSECSSON),
  whose failure sets LSECSSD and ends the MSI's PLL mode. It is line 24 of EXTI,
  with the vector LSECSS, whose interrupt and event wake the chip from Stop 0 to
  Stop 2. Without it, an LSE crystal that something on the board stops is a
  fault.
- STM32U545: the CRS, which measures the HSI48 against the pin CRS_SYNC, the LSE
  or SYNC events by software, and trims it, or has firmware trim it. Its source
  after reset is the start of a frame on the USB.
- STM32U545: RCC_CR keeps the enable bit of the clock that is SYSCLK, and of
  PLL1's source while it is PLL1, and RCC_BDCR keeps RTCSEL once it is set.
  Writes that clear or change them were faults.
- STM32U545: an LSI that is asked for again before LSIRDY drops starts as it
  does, which was a fault. ST's examples do so after a backup domain reset.
- STM32U545: has its pin NRST. A low level resets the chip and ends every
  low-power mode. The chip holds the pin low until it is let go after power-on
  and for the 20 µs of a reset of its own, which now takes that long.
- STM32U545: a transition on PC13 while the LSE runs from a crystal is a
  finding, on the parts in LQFP and UFQFPN packages, as the errata sheet has it
  disturb the LSE.
- STM32U545: a reset of revision Z in Stop 2 on the LDO with a RAM switched off,
  which may lock the chip, is a finding.
- STM32U535, STM32U545: all packages of the datasheets, from 48 to 100 pins,
  with and without the SMPS. Each part has its package, such as the
  STM32U545VET. The pins on VDDIO2, PG2 to PG15, need PWR_SVMCR's IO2SV, and
  VDDIO2 has to be on VDD's net.

### STM32U5: timers and RTC

- STM32U545: the RTC has its calendar, in BCD, binary or mixed mode with SSRUF
  and SSCLR, both alarms, the wakeup timer, the timestamp, the outputs RTC_OUT1
  and RTC_OUT2, the smooth calibration with LPCAL, the shifts of RTC_SHIFTR,
  ADD1H and SUB1H, its interrupt, and the flags that hardware clears, with
  ALRAFCLR, ALRBFCLR and WUTOCLR. It runs on the LSE, the LSI or the HSE divided
  by 32, which RTCSEL and RTCEN in RCC_BDCR give it. The HSE may not stop while
  the RTC counts it.
- STM32U545: TAMP has its 32 backup registers, the monotonic counter, the tamper
  inputs with edge detection and filtering, and internal tampers 5, 8 and 11. A
  tamper, BKERASE or BKBLOCK erases or blocks the backup registers, SRAM2, the
  backup SRAM and the cryptographic peripherals, and wakes the chip. An access
  to a blocked SRAM is a fault.
- STM32U545: TIM1 to TIM5, TIM8 and TIM15 to TIM17 have the DMA bursts, which
  TIMx_DCR's DBSS starts. A halfword write to TIMx_ARR and TIMx_CCRx, which was
  a fault, leaves bits 31:16 of a 16-bit timer's at 0.
- STM32U545: the timers capture the LSI, the LSE, the HSE over 32, the divided
  MSI and HSI16 of RCC_CCIPR1's TIMICSEL, MCO and the RTC's wake-up as TI1, and
  count the MSI, the HSI16, the LSE and the ETR pins of other timers as ETR.
  LPTIM1 and LPTIM2 capture clocks too. A change of TIMICSEL that does not stop
  the dividers first is a fault.
- STM32U545: TIM1, TIM8 and TIM15 to TIM17 have a dead-time of its own for the
  falling edge and the preload of both, with TIMx_DTR2.
- STM32U545: TIM1 to TIM5 and TIM8 have the encoder modes, with DIRF and TERRF
  and the encoder's clock as TRGO, and their slave mode can wait for the update
  event with SMSPE, as can that of TIM15.
- STM32U545: channels 3 and 4 of TIM1 to TIM5 and TIM8 have the pulse on
  compare, with its width in TIMx_ECR, and the direction output.
- STM32U545: the timers have dithering, of ARR and of CCRx, but not together
  with an encoder mode, a slave mode that resets the counter or a retriggerable
  one-pulse mode.
- STM32U545: OC1CE of TIM16 and TIM17 clears OCREF, which was ignored without a
  fault.
- STM32U545: the LPTIMs have their inputs. An edge of ETR or the end of a DMA
  transfer starts the counter, or restarts it with TIMOUT. Input1 is counted or
  clocks the LPTIM, in Stop mode too, LPTIM1 and LPTIM2 have the encoder mode,
  and LPTIM1 to LPTIM3 capture the counter at an edge of a channel's pin.
- STM32U545: a capture or an update event of LPTIM1 to LPTIM3 requests the DMA,
  the latter for a whole block, with BREQ.
- STM32U545: an LPTIM on the LSI or the LSE counts on in Stop 0 to Stop 2, or
  LPTIM2 in Stop 0 and Stop 1, and its interrupt wakes the chip.
- STM32U545: a write to LPTIM_CCMR1 too soon after another is a finding of the
  kind `Busy`, and was a fault. ST's HAL does that.
- STM32U545: the IWDG's early interrupt has EXTI's line 25, which wakes the chip
  from Stop 0 to Stop 2, and Stop mode takes an LSI or LSE that is still to get
  ready with its interrupt enabled.
- STM32U545: the IWDG takes a prescaler, a reload value and a window before it
  is started, and has them from then on.

### STM32U5: DMA and serial interfaces

- STM32U545: the alarms and the wakeup timer of the RTC and the pins of EXTI's
  lines trigger the DMAs, and the alarms the LPTIMs.
- STM32U545: the GPDMA works in Stop 0 and Stop 1, and the LPDMA in Stop 2 too,
  on the requests of the U(S)ARTs, LPUART1 and the LPTIMs and on triggers. The
  bus clocks run while a channel has something to do, or for the LPDMA all the
  time with PWR_CR2's SRDRUN.
- STM32U545: the U(S)ARTs, LPUART1, the SPIs and the I2Cs run on the kernel
  clocks that RCC_CCIPR1 and RCC_CCIPR3 select, among SYSCLK, the HSI16, the LSE
  and MSIK, where another than PCLK was a fault. The LPTIMs count the LSI, the
  HSI16 and the LSE too.
- STM32U545: a U(S)ART or LPUART1 with UESM works in Stop 0 and Stop 1, and
  LPUART1 in Stop 2 too, on the LSE, or on the HSI16 or MSIK, which start as a
  frame does or stay on with HSIKERON or MSIKERON. Its interrupt wakes the chip.
- STM32U545: with TRIGEN in SPI_AUTOCR an edge of a trigger starts a transfer of
  an SPI: the transfer complete event of a DMA's channel, a pin on a line of
  EXTI, an LPTIM's output or the RTC's alarm A or wakeup timer.
- STM32U545: the SPIs have TI mode, as a controller and as a target, but for the
  CRC in it. A controller waits for its target's RDY with RDIOM, and BPASS
  bypasses the prescaler where PCLK is below HCLK.
- STM32U545: the SPIs work in Stop 0 and Stop 1, and SPI3 in Stop 2 too, on the
  HSI16 or MSIK, as controllers and as targets, and so do the I2Cs with WUPEN,
  with I2C3 in Stop 2. Triggers start their transfers there, and the DMAs serve
  them.
- STM32U545: with TRIGEN in I2C_AUTOCR the same triggers start a transfer of an
  I2C, and TCDMAEN and TCRDMAEN have the DMA write its next command. FMP drives
  its pins in Fast-mode Plus, and ADDRACLR and STOPFACLR keep ADDR and STOPF
  clear.
- STM32U545: the USB as a full-speed device, with its eight endpoints for
  control, bulk, interrupt and isochronous transfers, double buffers, suspend,
  resume and the wake-up from Stop 0 and Stop 1 modes. Firmware with TinyUSB is
  a serial port on it, with the HSI48 trimmed by the CRS. A packet read within
  the 800 ns that ES0587 asks for is a finding. Link power management and
  battery charging detection are a fault.
- STM32U545: host mode of the USB, for a full-speed or low-speed device on its
  pins. It has the eight channels in both directions, the frame scheduler,
  double buffers, retries, suspend and remote wakeup. A low-speed device behind
  a hub is a fault.
- STM32U545: FDCAN1 has a model, for classic CAN frames and CAN FD: its message
  RAM with the filters, FIFOs and Tx queue, the monitoring, restricted and
  loop-back modes, the transceiver delay compensation, the timestamp and timeout
  counters and its interrupts. FDCAN1SEL selects its kernel clock. Timestamps
  can come from TIM3, and TX in FDCAN_TEST puts a level on the pin.
- STM32U545: LPGPIO1 has a model, and the LPDMA reaches it down to Stop 2 mode
  with LPGPIO1AMEN.

### STM32U5: external memories

- STM32U545: OCTOSPI1 has a model, for commands on one to eight lines in single
  and double transfer rate, with DQS: indirect mode, automatic status-polling
  mode and memory-mapped reads and writes, from which the core also runs code.
  It runs from SYSCLK, MSIK or the output Q of PLL1 or PLL2. HyperBus and
  REFRESH are there too, for a HyperRAM. WRAPSIZE is a fault once DCACHE1 is on.
- STM32U5: a read of an OCTOSPI that DQS strobes has no finding any more for
  what the memory sends after the last byte of the command. In memory-mapped
  mode it is the same for any read, for what is read ahead and the core does not
  ask for.
- STM32U545: the delay blocks have a model, with their length sampler. That of
  OCTOSPI1 delays the sampling of a read, and FRCK in OCTOSPI_DCR1 has the clock
  run on to calibrate it. That of SDMMC1 only measures SDMMC_CK, as SELCLKRX is
  still a fault.
- STM32U545: OTFDEC1 has a model, with standard encryption: it decrypts what is
  read through OCTOSPI1's window, and encrypts images for the external flash.
- STM32U545: DCACHE1 has a model of its registers, flags and commands. It speeds
  nothing up, and a read of external memory that has changed since the core read
  it, without an invalidation, is a fault.
- STM32U545: SDMMC1 has a model, for commands with their responses and busy, and
  blocks of data on one, four or eight lines at single data rate, through the
  FIFO or with the IDMA, with a single buffer or a linked list. For SDIO cards
  it has interrupts, Read Wait, and holding a transfer to suspend it. ICLKSEL
  and SDMMCSEL select its kernel clock. ST's HAL reads the empty FIFO when it
  asks a card for its SCR, which is a finding of the kind `UndefinedRegister`
  that has to be allowed.

### STM32U5: analog, audio and camera

- STM32U545: VREFBUF drives the pin VREF+ on the packages that have one, after
  the start-up time of the capacitor there. The ADCs and the DAC convert against
  VREF+. On the other packages, VREFBUF's control register can be read, and
  written with its reset value.
- STM32U545: DAC1, with both channels on their pins and as inputs of COMP1, its
  triggers, noise and triangle waves, DMA requests with one or two data, the
  output buffer and its calibration, and the sample and hold mode. It goes on in
  Stop 0 to Stop 2. An update before the cycles that HFSEL asks for is a fault.
- STM32U545: ADC4, the 12-bit ADC, with its regulator and calibration, both
  forms of the sequence, its triggers, DMA requests, watchdogs and oversampler,
  and VREFINT, VCORE, the temperature sensor, VBAT and the DAC as inputs. In its
  autonomous mode it converts in Stop 0 to Stop 2. Its watchdogs are ETR of TIM1
  and TIM8 and triggers of the DMAs. As internal tampers 7, 12 and 13, which
  erase SRAM2, they are a fault when enabled.
- STM32U545: ADC1, the 14-bit ADC, with its regulator, calibration and its
  factors, the regular and the injected group with their triggers, differential
  channels, the FIFO, offsets, gain, oversampler, DMA requests and watchdogs,
  which are ETR of TIM1, TIM3 and TIM8 and a trigger of the GPDMA. A sampling of
  ADC1 holds ADC4 with VREFPROT, and without 0 in the prescalers of both is a
  finding, by the errata sheet.
- STM32U545: the ADCs and the DAC run from HCLK, SYSCLK, PLL2's output R, the
  HSE, the HSI16 or MSIK. An ADC on HCLK with HPRE, or on PLL2 with an odd
  PLL2R, is a fault, as the manual rules both out.
- STM32U545: the comparator COMP1, with its pins and the parts of VREFINT as
  inputs, its speeds, hysteresis, polarity, blanking and lock. Its output goes
  to the pins, to EXTI's line 17, to the timers as TIx, ETR, OCREF clear and
  break, and to the LPTIMs, SPIs, I2Cs and DMAs as a trigger. It works on in
  Stop 0 to Stop 2. It needs voltages on the supply and on its inputs. One that
  is on without ANASWVDD set and BOOSTEN clear in SYSCFG_CFGR1, which may be
  written now, is a finding, by the errata sheet.
- STM32U545: OPAMP1, the operational amplifier, as a follower, with its
  programmable gain or with a circuit outside, with its slew rate, bandwidth and
  calibration. Its positive input can be the DAC. On the supply of the analog
  switches that ES0587 rules out it is a finding.
- STM32U545: SAI1 has a model. Each of its blocks sends or receives I2S, the
  justified formats, TDM and PCM, as a master or a slave, with MCLK, the
  synchronous mode, mono, mute, TRIS, its flags, the interrupt and the requests
  of the GPDMA. SAI1SEL selects its kernel clock. SPDIF, AC'97, companding, the
  PDM interface and the pin AUDIOCLK are faults.
- STM32U545: ADF1 has a model, with its clock generator, its serial interface in
  the SPI and Manchester modes, its CIC, reshape and high-pass filters, the
  sound activity detector, all the modes of acquisition, its FIFO, its interrupt
  and the requests of both DMAs. It works in Stop 0 to Stop 2. ADF1SEL selects
  its kernel clock. The last bits of a sample from the reshape and the high-pass
  filter may differ from the chip's, as their coefficients are not published.
- STM32U545: MDF1 has a model. It has two filters with all that the ADF's has,
  and also FastSinc and the filters of lower orders, the integrator, the offset
  compensation, the out-of-limit and the short-circuit detector, the snapshot
  mode, the triggers from the timers, and the interleaved transfer. It works in
  Stop 0 and Stop 1. MDF1SEL selects its kernel clock. ADC1 gives it its results
  with DMNGT at 10, and its break signals reach TIM1 and TIM8 with BKCMP7E and
  BK2CMP7E, which were faults.
- STM32U545: the DCMI and the PSSI have models. The DCMI captures frames of 8 to
  14 data lines with HSYNC and VSYNC or with embedded codes, JPEG too, and has
  the crop window and the selection of frames, lines and bytes. The PSSI
  receives or sends 8 or 16 bits with DE and RDY, on a pin each or on one. Both
  have their interrupt and the request of the GPDMA.

### STM32U5: accelerators

- STM32U545: the CORDIC, with its ten functions, its interrupt and its DMA
  requests. Its results are within the error that the manual gives for the
  number of iterations, but their lowest bits are not those of the chip.
- STM32U545: the FMAC, with its FIR and IIR filters, its interrupt and its DMA
  requests. No document has the time that an output sample takes. The model has
  a cycle for each coefficient.
- STM32U545: the HASH, with MD5, SHA-1, SHA-224 and SHA-256, HMAC, the saving
  and restoring of its context, its interrupt and its DMA request. The context
  has a layout of the model's own.
- STM32U545: the AES, with keys of 128 and 256 bits, ECB, CBC, CTR, GCM, GMAC
  and CCM, the saving and restoring of a message, its interrupt and its DMA
  requests. AES_SUSPxR have a layout of the model's own.
- STM32U545: the SAES, with ECB and CBC, software keys, wrapped keys, keys that
  the AES takes from it, and the DMA requests. The hardware key DHUK is a
  stand-in of the model's own, and the boot hardware key is a fault.
- STM32U545: the PKA, with all its operations on integers, for RSA and on
  elliptic curves, in the times of the manual, its errors and its interrupt.
- STM32U545: the RNG, with its timing, its clock checker and its interrupt. Its
  numbers follow from the simulation's seed.

### STM32U5: ST's HAL and Embassy

- STM32U545: BOOSTEN in PWR_VOSR may be set before RCC selects the source of
  PLL1, as ST's HAL does, which was a fault. SYSCLK above 55 MHz without the
  booster is a finding, and no longer a fault.
- STM32U545: firmware built with Embassy starts. PWR has the monitors of VDDUSB
  and VDDA, RCC resets SYSCFG alone, and a timer's register that holds 0 can be
  read without its clock.
- STM32U545: what Embassy's drivers write and the manual gives no effect is no
  fault: the reserved bits of SPI_IFCR and those of WUS in USART_CR3, SUSP of a
  DMA channel that is off, and 0 to CxTR3 of a channel without 2D addressing.
- STM32U545: ST's `HAL_DeInit` runs, which sets the bits of the peripheral reset
  registers that other chips of the series have, and resets RAMCFG.
- STM32U5: PWR_WUCR2 takes the bits of WUSELx that ST's
  `HAL_PWR_EnableWakeUpPin` writes to it besides the polarity, and RAMCFG_MxICR
  the SRAMBUSY of `HAL_RAMCFG_Init`, which were a fault.

### STM32F411

- STM32F411: the flash's wait states cost the core time, and the prefetch and
  the two caches of FLASH_ACR save it, close to what a chip takes. Code from
  flash ran as if it had no wait states, so firmware with a LATENCY of 1 or more
  now takes more cycles.
- STM32F411: a load from the SRAM right after a store to it takes a cycle more,
  as on the chip.
- STM32F411: RCC and PWR behave as measured on a chip. PWR_CSR's VOSRDY rises
  20.8 µs after PLLON, no longer with PLLRDY. PWR takes half-words and bytes,
  and VOS written as 00 reads 01, where both were faults. HSEBYP in RCC_CR
  survives all resets but a power-on reset. Bit 29 of RCC_PLLCFGR can be
  cleared, and RCC_AHB1LPENR and RCC_APB2LPENR have other reset values.
- STM32F411: the flash interface behaves as measured on a chip. A write with
  several errors sets the flag of each. A 1 programmed over a 0 leaves the 0, a
  write to the flash while BSY is set waits, and one write can select an erase
  or change an option and start it, all of which were faults. Erases go by nWRP
  in FLASH_OPTCR, and programming by the option bytes.
- STM32F411: the DMAs behave as measured on a chip. A stream that is enabled
  with its flags set does not start, which is still a finding. In circular and
  double-buffer mode each port goes on to the next block by itself: CT changes
  as the last item is read from memory, and a block that is not a multiple of
  the FIFO's threshold is not flushed at its end.
- STM32F411: the IWDG behaves as measured on a chip. Firmware may write IWDG_PR
  and IWDG_RLR before it starts the watchdog, which was a fault. PVU and RVU
  stay set until the start then. An update takes 6 periods of the LSI, not 5.
- STM32F411: the RTC behaves as measured on a chip. The calendar counts from 1.5
  RTCCLK cycles after INIT is cleared, not from 4, and the wakeup timer's flag
  rises half a cycle earlier. The backup registers take bytes and half-words,
  which was a fault. Enabling the tamper input at its active level is no event.
- STM32F411: the RTC's smooth calibration, RTC_CALR, with RECALPF. The cycles
  that it masks and adds are those of a chip, whose wakeup timer counts RTCCLK
  uncalibrated. It was a fault, and still is with CALIB, and with CALP and CALW8
  or CALW16 together.
- STM32F411: the USARTs behave as measured on a chip. RXNE rises at the end of
  the stop bit, with RTS and ORE a bit before it, and ONEBIT only keeps NE from
  being set. With OVER8, a start bit may have one high sample, which was a
  fault.
- STM32F411: the USART's registers and SPI_DR take bytes. A byte written to a
  USART register lands in both of its bytes, and one written to SPI_DR with
  frames of 16 bits is sent twice, as on a chip. They were faults.
- STM32F411: an I2C that receives with POS set acknowledges the first byte
  whatever ACK is, as measured on a chip.
- STM32F411: the write to SPI_CR1 that clears MODF does not set SPE or MSTR, and
  an SCK that runs while an SPI target is not selected leaves its CRC alone,
  which made the next frame a fault. Both were measured on a chip.
- STM32F411: NSS that rises in the middle of an SPI target's frame ends the
  frame without RXNE, as on a chip. It was a fault, and still is with the CRC or
  with SSM.
- STM32F411: the channels of timers and the pin of EXTI line 11 trigger the ADC,
  channel 16 is the temperature sensor and VBAT, as channel 18 is, and the
  watchdog compares results of any resolution and injected ones with an offset,
  all of which were faults. A start during a regular conversion is ignored, as
  measured on a chip, and was a fault too.
- STM32F411: SYSCFG's registers and EXTI's take bytes and half-words, and
  SYSCFG_CMPCR switches the I/O compensation cell on, whose READY follows after
  9 µs, all of which were faults. They do as measured on a chip.
- STM32F411: bytes, half-words and unaligned words of the bit-band aliases, and
  LDM, STM, LDRD and STRD there, which were faults.
- STM32F411: A write that sets the bit of OC1M[3] in TIMx_CCMRx, which its
  timers do not have, is refused as one of a reserved bit.

### STM32F303

- STM32F303: MEM_MODE in SYSCFG_CFGR1 shows the SRAM at address 0, which was a
  fault.

### STM32C031 and STM32G071

- The STM32C031's and STM32G071's flash interface programs double words and
  erases pages and the main flash, with FLASH_KEYR, FLASH_SR and FLASH_CR, their
  error flags and interrupt, and the times of the datasheets. Reads of the flash
  wait while it is busy. Fast programming, the OTP area and the option bytes are
  faults.
- USART1 and I2C1, and USART2 on the STM32G071, run from the HSI as RCC_CCIPR
  selects it: HSI16 on the STM32G071 and HSIKER, HSI48 divided by HSIKERDIV, on
  the STM32C031. RCC refuses Stop mode while one of them is clocked on it.
- USART1, and USART2 on the STM32G071, run from the LSE as RCC_CCIPR selects it.
  RCC refuses Stop mode while one of them is clocked on it, as the LSE runs on
  there and the model would stop the USART's clock.
- SPI1 of the STM32C031 and STM32G071 has I2S mode, as the PY32F040's has, as a
  controller and as a target, on SYSCLK with the AHB prescaler at 1. RCC refuses
  the other I2S1SEL clocks, and a change of HPRE while I2SE is set. ASTRTEN is a
  fault. The F303's I2SMOD refusal and those of SPI_I2SCFGR's reserved bits have
  new messages, and I2SE without I2SMOD is a fault there too.
- STM32G071: SPI2's SPIx_I2SCFGR and SPIx_I2SPR, which SPI2 lacks, read as 0 and
  take a write of 0, as on the chip, so that ST's HAL can set up SPI2. A write
  of anything else is still a fault.
- STM32G071: SYSCFG_CFGR1 takes UCPD1_STROBE and UCPD2_STROBE, which CubeMX's
  HAL_MspInit sets, so that ST's examples get past their start.

### Several chips

- `blueprint` and `CHIPS` have the STM32F303xE, the STM32F411xE and the
  STM32U5s, so they can be built by the name of a part.
- The USARTs and LPUARTs of the STM32C031, STM32G071, STM32F303 and STM32U545
  take words of 7 and 9 bits, and parity, with PE and PEIE. M, PCE and PS may
  not change while UE is set.
- The same USARTs and LPUARTs detect an idle line after a frame, with IDLE and
  IDLEIE, which HAL_UARTEx_ReceiveToIdle needs.
- The same USARTs and LPUARTs have RTS and CTS flow control, with CTSIF and
  CTSIE, on the pins that carry their CTS and RTS.
- The USARTs with the full feature set, the LPUARTs and all of the STM32U545's
  have their FIFOs, with FIFOEN, which was a fault.
- A USART or LPUART whose UE is cleared while it sends, but for those of the
  STM32F411, discards what it was sending, which was a fault. ST's HAL does so
  during the idle frame.
- USART_ICR and LPUART_ICR take the bits of flags that they do not clear.
  Embassy writes to them what it read from USART_ISR.
- A write that clears UE in USART_CR1 may change M, PCE, PS and FIFOEN with it,
  which was a fault. ST's `HAL_UART_DeInit` does so. The STM32F411 is as before.
- The SPIs of the STM32C031, STM32G071 and STM32F303 compute a CRC with CRCEN,
  send it with CRCNEXT and check it with CRCERR, as controllers and as targets,
  with frames of 8 or 16 bits and a CRC of the same length. The DMA's automatic
  CRC, the receive-only modes, LSBFIRST and TI mode with CRCEN are faults.
- The I2Cs of the STM32C031, STM32G071, STM32F303 and STM32U545 work as targets,
  with 7-bit own addresses in I2C_OAR1 and I2C_OAR2, OA2MSK and the general
  call, ADDR, DIR, ADDCODE, NACK and ADDRIE, and the clock stretching of RM0490.
  Another controller's START with an own address on was a fault. Target byte
  control, NOSTRETCH and 10-bit own addresses are faults.
- STM32C031, STM32G071, STM32F303 and STM32U545: ADDRCF clears an I2C's START.
- The timers take a halfword write to every register, which the APB bridge
  copies into both halves of the word. It was a fault for a register with bits
  in both. A copy that lands in a bit the model does not have is still a fault,
  and one in a reserved bit has no effect. Byte writes stay a fault.
- Timers: a system break from before a reset no longer sets SBIF after it.
- The RTC starts in the 12-hour format with the hour 0 that a reset leaves,
  which was a fault. ST's `HAL_RTC_Init` does so.
- STM32F3 and STM32F411: WWDGRST in RCC_APB1RSTR resets the WWDG and stops the
  watchdog, which was a fault.
- STM32F3, STM32F411 and STM32U5: the cycle counter of the DWT, CYCCNT, which
  was a fault.
- Has what `microsim-py32` 0.3.0 and `microsim-ch32` 0.1.0 need.

## 0.2.0

Adds the STM32F411 and the STM32U545, models most of the STM32F303's
peripherals, brings the STM32G071 closer to the hardware, and hides the models
of the peripherals.

### Breaking changes

- The models of the peripherals, such as `timer` and `usart`, are no longer part
  of the API, nor are the modules of the series, such as `g0`, and what a
  `Family` or a `Description` says to the models. `CHIPS` has the descriptions
  of the STM32C031 and the STM32G071, and `part` of a chip's module those of its
  parts. Some of it is still public for `microsim-py32`, but not documented, and
  may change in any release. The chips, their `Config`, `Mcu` and `Standalone`
  stay as they were.
- `Config::param`, `param_force`, `set_option`, `revision`, `unique_id` and
  `factory_word` fail with `microsim_core::part::SetupError`, which was a
  `String`.
- Uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

### New chips

- Adds the STM32F411, as `stm32f411`. It models RCC with the clock outputs MCO1
  and MCO2, PWR without its low-power modes, the flash interface with its OTP
  area and option bytes but without the brown-out reset and PCROP, the GPIO
  ports, SYSCFG, EXTI, TIM1 to TIM5, TIM9 to TIM11, the IWDG, the WWDG, the CRC,
  DBGMCU, the RTC without its calibrations, the ADC with its temperature sensor,
  VREFINT and VBAT, started by software or by TRGO of a timer, USART1, USART2,
  USART6, SPI1 to SPI5 without I2S and TI modes, I2C1 to I2C3 without SMBus mode
  and packet error checking, and DMA1 and DMA2, with their FIFOs, bursts and
  double-buffer mode, for the ADC, the USARTs, the SPIs, the I2Cs and the
  timers. The PLL's lock time is a parameter of the chip, tLOCK, of 75 to 300
  µs, and the factory's calibration values of the ADC follow from the chip's
  parameters. It has the bit-band aliases of the SRAM and the peripherals. Its
  other peripherals have no models yet.
- Adds the STM32U545, in `stm32u545`, with its Cortex-M33 core, its flash and
  its SRAMs but for the backup SRAM, the unique ID and the size of the flash. It
  models DBGMCU, of revision Y or Z, RCC with the MSI, the HSI16, the HSE, the
  LSI, the LSE and PLL1 as clocks, up to 160 MHz, PWR without its low-power
  modes and voltage monitors, the GPIO ports, EXTI with the lines of the pins,
  SYSCFG, RAMCFG with the wait states of the SRAMs, the U(S)ARTs and LPUART1 on
  their PCLK and without the autonomous mode, SPI1 to SPI3 on their PCLK,
  without TI mode, the RDY signal and the autonomous mode, I2C1 to I2C4 as
  controllers on their PCLK, without Fast-mode Plus' drive and the autonomous
  mode, TIM1 to TIM8 and TIM15 to TIM17 without dithering, encoder modes and DMA
  bursts, LPTIM1 to LPTIM4 on PCLK1 or MSIK and without inputs, triggers and DMA
  requests, GPDMA1 and LPDMA1 with their linked lists, 2D addressing and
  triggers, for the U(S)ARTs, LPUART1, the SPIs, the I2Cs and the timers, the
  IWDG, the WWDG, the CRC, and FLASH_ACR and the ICACHE, but for what these two
  do to the time of an instruction. The other peripherals have no model:
  touching one stops the run with a fault that names the register.

### STM32F303

- Models the U(S)ARTs, as those of the STM32G071 without the prescaler, USART1
  on PCLK2 and the others on PCLK1. Firmware that used one faulted before.
- Models DMA1 and DMA2, with the requests of the U(S)ARTs and the timers ORed on
  the channels of RM0316 tables 76 and 78. Two requests at once on a channel are
  a fault. Firmware that used the DMAs faulted before.
- Models TIM1 and TIM8, each with its BRK, UP, TRG_COM and CC vectors. TIMx_OR,
  which remaps the ADCs' watchdogs, faults. TIM20 is a kind of its own, `tim20`,
  without a model. Firmware that used TIM1 or TIM8 faulted before.
- Models TIM2, TIM3 and TIM4, TIM2 with 32 bits. TIM3 and TIM4 are a kind of
  their own, `tim3`, as their ARR resets to 0xFFFF. Firmware that used them
  faulted before.
- Models TIM6 and TIM7, on twice PCLK1 where APB1's prescaler is more than 1.
  Firmware that used them faulted before.
- Models TIM15, TIM16 and TIM17, without a break filter. TIM16's TI1 remaps are
  refused. Firmware that used them faulted before.
- Models SPI1 to SPI4, SPI1 and SPI4 on PCLK2 and the others on PCLK1, with
  their DMA requests. An SCK above DocID026415 table 74's 18 MHz is a finding,
  or a fault on SPI1 and SPI4, where it is allowed up to 24 MHz with VDD at 2.7
  V or more. SPI1 and SPI4 have no I2S registers. Firmware that used the SPIs
  faulted before.
- Models I2C1 to I2C3 as controllers, on the HSI, with their DMA requests. With
  PE set, HCLK has to be a multiple of 8 MHz and stays as it is, and RCC refuses
  to clear HSION. A START with ERRIE set is a finding, by ES0261 section 2.6.6.
  Firmware that used the I2Cs faulted before.
- Models the RTC: its calendar, alarms A and B, the wakeup timer and the 16
  backup registers, behind PWR_CR's DBP. Its interrupts reach the core through
  EXTI lines 17, 19 and 20, which now have the vectors RTC_Alarm, TAMP_STAMP and
  RTC_WKUP, and take their edges and software triggers, where those faulted. It
  has the timestamp on PC13, the tamper inputs on PC13, PA0 and PE6, and
  RTC_ALARM and RTC_CALIB on PC13. The calibrations, and RTC_TAFCR's control of
  PC13 to PC15, fault. Firmware that touched the RTC faulted before.
- Models the WWDG, with WDGTB in two bits of WWDG_CFR. Firmware that used it
  faulted before.
- Models the CRC, with 8 bits in CRC_IDR. Firmware that used it faulted before.
- Models DBGMCU on the core's private peripheral bus, with DBGMCU_IDCODE
  0x1003_0446 for revision Y, the one silicon revision of the description.
  Firmware that touched DBGMCU faulted before.
- Has the 16 Kbytes of CCM SRAM at 0x1000_0000, which only the core reaches, and
  whose pages SYSCFG_RCR protects from writes. A write to a protected page
  faults. An access to the CCM SRAM faulted before.
- Has the bit-band aliases of the SRAM and the peripherals. An access to one
  faulted before.
- SYSCFG requests the FPU interrupt, IRQ 81, while one of FPSCR's flags that
  SYSCFG_CFGR1's FPU_IE enables is set, as a level, as on a revision Y
  STM32F303RET6. It never requested it before.
- Describes the alternate functions of the pads, with the signals of each kind
  of peripheral. A pin that selects EVENTOUT or IR_OUT is driven to an unknown
  level, as on the other chips, where it was left to its pull.
- The PLL locks after this chip's tLOCK, a parameter of the chip's description,
  and HSIRDY rises this chip's tSU(HSI) after HSION. The HSI took 2 µs on every
  chip before, and a random chip now takes 1 to 2 µs.

### STM32G071

- Models SYSCFG, with SYSCFG_CFGR1, SYSCFG_CFGR2, the interrupt line status
  registers, Fast-mode Plus and the IRTIM, whose IR_MOD 10 selects USART4. A
  timer channel whose output is disabled gives the IRTIM a low, as a revision B
  chip's does. Firmware that touched SYSCFG faulted before.
- Models the RTC's timestamp on RTC_TS, TSE and TSEDGE, with TSF, TSOVF and
  TSIE. Firmware that set TSE faulted before.
- Models the timestamp of tamper events, TAMPTS. With it, the flag of a tamper
  input in edge detection rises three ticks of ck_apre after the event, with
  TSF. Firmware that set TAMPTS faulted before.
- Models the RTC's output TAMPALRM on RTC_OUT1 and RTC_OUT2, with OSEL, POL,
  TAMPALRM_TYPE, TAMPALRM_PU, TAMPOE and OUT2EN. The RTC drives the pin whatever
  the GPIO's setup, and IDR reads 0 for it. Firmware that set OSEL or TAMPOE
  faulted before.
- Models the RTC's calibration output CALIB, with COE and COSEL, where the
  prescalers make it a square wave. Firmware that set COE faulted before.
- The RTC's wakeup timer restarts its divider at the RTCCLK edge that takes
  WUTE, and WUTF rises 1.5 periods after (WUT + 1) of its cycles, on a falling
  edge. Counting ck_spre, it counts the seconds from 1.5 periods after that
  edge. WUTWF falls and rises one edge after that edge, and stays set in
  initialisation mode. RTC_WUTR ignores a write while WUTE is set, where it
  faulted. All as a revision B chip has them.
- The RTC's calendar ticks on RTCCLK's falling edges, and counts from the second
  edge after INIT is cleared, where it counted from the fourth, as a revision B
  chip does. Reads of RTC_TR, RTC_DR and RTC_SSR, and the calendar's overflow,
  come half a period earlier and two edges sooner.
- The RTC takes a write of INIT or ALRxE at the first RTCCLK edge at least 15
  bus cycles after it, as a revision B chip does. A write closer to an edge than
  that waits for the next one, where it was taken at once.
- ALRAWF and ALRBWF in RTC_ICSR always read 1, and RTC_ALRMAR and RTC_ALRMBR
  ignore a write while their alarm is enabled outside initialisation mode, as a
  revision B chip has them. Before, the flags fell while the alarm was enabled
  or in initialisation mode, and such a write faulted.
- A write to RCC_BDCR that would change RTCSEL once it is set keeps RTCSEL and
  takes the rest of the write, as a revision B chip does. It faulted before.
- TAMP_IN1 on PC13, in the RTC domain, sees its pin while TAMP1E is clear, so
  that enabling it at its active level no longer sets TAMP1F. TAMP_IN2 on PA0
  still does, as a revision B chip has it.
- TIM16's TI1SEL selects the RTC's wakeup timer, which rises with WUTF whether
  WUTIE is set or not, as on a revision B chip. It faulted before.
- TIM1 and TIM15 count PLLQCLK where RCC_CCIPR's TIM1SEL and TIM15SEL select it,
  as a revision B chip does. TIM1SEL faulted before, and TIM15SEL was taken but
  did nothing. While either runs from PLLQCLK, RCC refuses what would leave PCLK
  not from PLLRCLK or PLLQCLK not a whole multiple of 2 or more of it, and Stop
  mode.
- Revision B: TIM16 and TIM17 count SYSCLK with the AHB prescaler above 1 too,
  as the chip does, where RCC refused the prescaler while either was clocked. A
  SYSCLK above four times PCLK, from both prescalers, is the erratum's finding.
- RCC samples LSEON every second LSE cycle, as a revision B chip does. LSERDY
  drops 4 LSE cycles after the sample that sees LSEON clear, 5 to 6 after the
  clear, where it dropped 6 after it. LSEON set again before that sample keeps
  the LSE running, and set again after it starts the LSE as LSERDY drops.
  Setting LSEON again before LSERDY dropped faulted before.
- PWR takes accesses while RCC_APBENR1's PWREN is clear, as a revision B chip
  does. Its registers read their values, but PWR_SR2 reads 0x0000_0300, and
  writes are ignored. Such accesses faulted before.
- A write of PWR_CR1's VOS while VOSF is set takes and starts the regulator
  again, and one of 0b00 or 0b11 keeps the range, as a revision B chip does.
  Both faulted before.
- Leaving Standby keeps RCC_CSR's reset flags, as a revision B chip does. It
  cleared them before.
- 13 cycles of the wake-up time from Stop 0 and Stop 1 are cycles of HCLK, so a
  chip woken at HCLK below 16 MHz takes longer, as a revision B chip does. The
  times stay those of DS12232 at 16 MHz.
- LPUART1's transmitter ends its fractional bits, as a revision B chip does,
  ⌊(2n - 1) × LPUARTDIV / 512⌋ + ⌈⌊LPUARTDIV / 256⌋ / 2⌉ cycles after a run of
  frames begins, where it ended them at ⌊n × LPUARTDIV / 256⌋.

### Several chips

- STM32G071 and STM32C031: USART1 and I2C1, and the G071's USART2, run from
  SYSCLK where RCC_CCIPR selects it, whatever the prescalers. It faulted before.
  RCC refuses a change of their kernel clock while they are clocked.
- STM32C031 and STM32G071: GPIO PA11 and PA12 read 0 while PA11_RMP or PA12_RMP
  leaves them without their pin, and their outputs and pulls go nowhere, as on a
  revision B STM32G071. They kept their own levels before.
- SYSCFG_ITLINEx shows each source at the bit that its peripheral's interrupt in
  the chip's description gives, and the registers of the lines that the
  description has.
- The fault of a GPIO port without its clock names RCC, not RCC_IOPENR, which
  only some series have.

## 0.1.0

The first release, with the STM32C031, STM32G071 and STM32F303.
