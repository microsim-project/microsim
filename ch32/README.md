# microsim-ch32

WCH's CH32V microcontrollers for Microsim: the CH32V003, with its QingKe V2A
core. RCC, the GPIO ports, AFIO, EXTI, the DMA, TIM1, TIM2, USART1, SPI1, I2C1,
ADC1, the IWDG, the WWDG, PWR, the debug module's data registers, the flash
interface, SysTick and the PFIC, its interrupt controller, have models. Any
other peripheral stops the run with a fault that names it and its register when
the firmware touches it.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
