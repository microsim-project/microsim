# Changelog

What changes for users of `microsim-ch32`.

## 0.1.0 (unreleased)

- CH32V003: runs firmware from the flash on a QingKe V2A core, with RCC, the
  GPIO ports, AFIO, EXTI, the DMA, TIM1, TIM2, USART1, SPI1, I2C1, ADC1, the
  IWDG, the WWDG, PWR, the debug module's data registers, the flash interface,
  SysTick and the PFIC. Touching another peripheral is a fault that names it and
  the register.
- The option bytes are set with `Config::option`, or by firmware for the next
  reset. The write protection and the read protection keep the flash from
  changes.
