# Changelog

What changes for users of `microsim-stm32`.

## 0.2.0 (unreleased)

- STM32G071: TAMP_IN1 on PC13, in the RTC domain, sees its pin while TAMP1E
  is clear, so that enabling it at its active level no longer sets TAMP1F.
  TAMP_IN2 on PA0 still does, as a revision B chip has it.
- STM32G071: models the RTC's timestamp on RTC_TS, TSE and TSEDGE, with TSF,
  TSOVF and TSIE. Firmware that set TSE faulted before.
- STM32G071: models the timestamp of tamper events, TAMPTS. With it, the flag
  of a tamper input in edge detection rises three ticks of ck_apre after the
  event, with TSF. Firmware that set TAMPTS faulted before.
- STM32G071: models the RTC's output TAMPALRM on RTC_OUT1 and RTC_OUT2, with
  OSEL, POL, TAMPALRM_TYPE, TAMPALRM_PU, TAMPOE and OUT2EN. The RTC drives the
  pin whatever the GPIO's setup, and IDR reads 0 for it. Firmware that set OSEL
  or TAMPOE faulted before.
- STM32G071: models the RTC's calibration output CALIB, with COE and COSEL,
  where the prescalers make it a square wave. Firmware that set COE faulted
  before.
- STM32F303: describes the alternate functions of the pads, with the signals
  of each kind of peripheral. A pin that selects EVENTOUT or IR_OUT is driven
  to an unknown level, as on the other chips, where it was left to its pull.
- STM32F303: models the U(S)ARTs, as those of the STM32G071 without the
  prescaler, USART1 on PCLK2 and the others on PCLK1. Firmware that used one
  faulted before.
- STM32F303: models the WWDG, with WDGTB in two bits of WWDG_CFR. Firmware
  that used it faulted before.
- STM32F303: models the CRC, with 8 bits in CRC_IDR. Firmware that used it
  faulted before.
- STM32F303: models DMA1 and DMA2, with the requests of the U(S)ARTs and the
  timers ORed on the channels of RM0316 tables 76 and 78. Two requests at once
  on a channel are a fault. Firmware that used the DMAs faulted before.
- STM32F303: models TIM6 and TIM7, on twice PCLK1 with APB1's prescaler above
  1. Firmware that used them faulted before.
- STM32F303: models TIM2, TIM3 and TIM4, TIM2 with 32 bits. TIM3 and TIM4 are
  a kind of their own, `tim3`, as their ARR resets to 0xFFFF. Firmware that
  used them faulted before.
- STM32F303: models TIM15, TIM16 and TIM17, without a break filter. TIM16's
  TI1 remaps are refused. Firmware that used them faulted before.
- STM32F303: models TIM1 and TIM8, each with its BRK, UP, TRG_COM and CC
  vectors. TIMx_OR, which remaps the ADCs' watchdogs, faults. TIM20 is a kind
  of its own, `tim20`, without a model, as its vectors are past IRQ63.
  Firmware that used TIM1 or TIM8 faulted before.
- STM32F303: models SPI1 to SPI3, SPI1 on PCLK2 and the others on PCLK1, with
  their DMA requests. An SCK above DocID026415 table 74's 18 MHz is a finding,
  or a fault on SPI1, where it is allowed up to 24 MHz with VDD at 2.7 V or
  more. SPI1 has no I2S registers. SPI4 is a kind of its own, `spi4`, without
  a model, as its vector is past IRQ63. Firmware that used the SPIs faulted
  before.
- STM32F303: models I2C1 and I2C2 as controllers, on the HSI, with their DMA
  requests. With PE set, HCLK has to be a multiple of 8 MHz and stays as it
  is, and RCC refuses to clear HSION. A START with ERRIE set is a finding, by
  ES0261 section 2.6.6. I2C3 is a kind of its own, `i2c3`, without a model,
  as its vectors are past IRQ63. Firmware that used the I2Cs faulted before.
- `dma::add_f3` and `dma::F3_CHANNELS` are the STM32F3's DMA, and
  `dma::Traits::STM32F3` its traits.
- `timer::add_on` adds a timer on a chosen APB, and `timer::f3` has the STM32F3's
  timers.
- `spi::add_f3` is the STM32F3's SPI, and `i2c::add_f3` its I2C.
- `Clocks::hold_hsi` and `Clocks::hsi_held` keep HCLK and the HSI for a
  peripheral that counts the HSI's periods, and `Clocks::hsi_ready_at` says
  when the HSI is ready.
- `dmamux::Routes::progress` gives what the DMA channel that serves a request
  signal has done, with a DMAMUX or without, as `dmamux::Progress`.
- `crc::add_f3` and `crc::F3_IDR` are the STM32F3's CRC.
- `wwdg::add_f3` and `wwdg::F3_WDGTB` are the STM32F3's WWDG.
- `usart::add_f3` and `usart::F3_REGISTERS` are the STM32F3's USART.
- `clocks::Apb` names an APB, `clocks::apb_of` the one a peripheral is on, and
  `Clocks::divider` its PCLK's divider.
- `rtc::Prescaler::tick_after` gives the tick of ck_apre after an edge.
- `PortInputs::reads_nothing` tells whether the input buffer of a pin is off.
- Breaking: `Family` has a new field, `rtc_domain_output`, `Description` two,
  `timestamp_input` and `rtc_outputs`, `PortInputs` two, `timestamp` and
  `rtc_output`, and `Shared` seven, `tampts`, `tamper_events`, `rtc_outputs`,
  `voltage_scale`, `pll_ready_at`, `rails` and `lsc_is_on`.
- Adds the STM32U545, in `stm32u545`, with a Cortex-M33 core that has no
  exceptions yet. None of its peripherals has a model: touching one stops the
  run with a fault that names the register.
- Breaking: `CoreConfig` has a new variant, `Armv8m`, `Family` two new fields,
  `msi` and `nrst_pulse`, and `Description` one, `msi_frequency`.
- Adds the STM32F411, as `stm32f411`, with the STM32F4 series in `f4` and
  `Family::F4`. It models RCC, PWR without its low-power modes, FLASH_ACR, the
  GPIO ports, SYSCFG, EXTI, USART1 and USART2. Its other peripherals have no
  models yet.
- Adds `usart::f4`, the USART with one status register, which `microsim-py32` had.
  It has LIN, IrDA and smartcard mode for a series whose `Traits` have `modes`.
- The fault of a GPIO port without its clock names RCC, not RCC_IOPENR, which
  only some series have.
- A model behind `lacking::add` still does what it does without a clock, such as
  a timer's break.
- The model of the DMA has the channels and interrupts of its description, seven
  for example. `dma::SEVEN_CHANNELS` lists the registers of these.
- STM32G071: models SYSCFG, with SYSCFG_CFGR1, SYSCFG_CFGR2, the interrupt
  line status registers, Fast-mode Plus and the IRTIM, whose IR_MOD 10 selects
  USART4. Firmware that touched SYSCFG faulted before.
- SYSCFG_ITLINEx shows each source at the bit that its peripheral's interrupt
  in the chip's description gives, and the registers of the lines that the
  description has.
- Breaking: `dma::Traits` has `half` for `half_of_one`: after how many items of
  a block HTIF rises.
- Breaking: `PeripheralDescription` has a new field, `interrupt_sources`.
  `syscfg::REGISTERS` no longer holds SYSCFG_ITLINEx, which `syscfg::ITLINES`
  does, and `syscfg::MODEL` is SYSCFG's model on the STM32C0. `syscfg::add`
  takes a `syscfg::Layout`, and `syscfg::FMP` no longer has I2C_PC14_FMP,
  which `syscfg::I2C_PC14_FMP` is.
- STM32F303: the PLL locks after this chip's tLOCK, a parameter of the chip's
  description, and HSIRDY rises this chip's tSU(HSI) after HSION. The HSI took
  2 µs on every chip before, and a random chip now takes 1 to 2 µs.
- Breaking: `dmamux::Routes` has a new field, `fixed`, where the DMAs of the
  STM32F3 tell what they do.
- Breaking: `timer::Capabilities` has a new field, `reload`: TIMx_ARR after
  reset.
- Breaking: uses `microsim-core` 0.2.0 and `microsim-loader` 0.2.0.

## 0.1.0

The first release, with the STM32C031, STM32G071 and STM32F303.
