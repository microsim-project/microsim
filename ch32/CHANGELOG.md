# Changelog

What changes for users of `microsim-ch32`.

## 0.1.0

The first release. It simulates WCH's CH32V003. What a model lacks is a fault
that names the register.

- Runs firmware from the flash on a QingKe V2A core, with RCC, the GPIO ports,
  AFIO, EXTI, the DMA, TIM1, TIM2, USART1, SPI1, I2C1, ADC1, the IWDG, the WWDG,
  PWR, EXTEN, the debug module, the flash interface, SysTick and the PFIC.
- The option bytes are set with `Config::option`, or by firmware for the next
  reset. The write protection and the read protection keep the flash from
  changes.
- Standby mode stops HCLK until EXTI wakes the chip, for which it takes the
  parameter `tWUSTDBY`. With the option `STANDYRST` at 0 it resets the chip.
- A reset other than the one at power-on holds the chip for the parameter
  `tRSTTEMPO(other)`, 300 us. For an external reset, that is from when NRST
  rises.
- RCC puts a clock out on PC4 with MCO, takes a clock on PA1 with HSEBYP, and
  trims the HSI with HSITRIM.
- EXTEN's operational amplifier drives PD4, which the ADC converts, from the
  circuit that the board has around it.
- CAPOV and CAPLVL have the timers' captures show an overflow and the level of
  the edge, and TIM1 captures the LSI with TIM1_IREMAP.
- USART1 has its LIN, IrDA and smartcard modes.
- The debug interface answers a debugger on PD1, SWIO, and gives it the debug
  module. It halts, resumes and resets the core, steps it, sets breakpoints,
  reads and writes registers and memory, and programs the flash as ch32fun's
  minichlink does.
- `Config::boot_loader` puts a boot loader into the system memory, in place of
  the factory's. It starts at power-on as the option `START_MODE` says, and
  after a software reset as `MODE` in `FLASH_STATR` says. Without one the chip
  starts in the main flash.
- The chip ID at 0x1FFF_F7C4 is the one that WCH's SDK lists for the part.
