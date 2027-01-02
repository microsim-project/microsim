# microsim-stm32

ST's STM32 microcontrollers for Microsim: the STM32C031, STM32G071, STM32F303,
STM32F411, STM32U535, STM32U545, STM32U575, STM32U585, STM32U595, STM32U599,
STM32U5A5 and STM32U5A9.

The [page of each chip][hardware] has what is not modelled. That stops the run
with a fault that names it when the firmware touches it.

[hardware]: https://microsim-project.github.io/microsim/main/hardware.html

Each series needs its feature, and none is on by default:

| Feature   | Chips                                                                |
| --------- | -------------------------------------------------------------------- |
| `stm32c0` | STM32C031                                                            |
| `stm32f3` | STM32F303                                                            |
| `stm32f4` | STM32F411                                                            |
| `stm32g0` | STM32G071                                                            |
| `stm32u5` | STM32U535, STM32U545, STM32U575, STM32U585, STM32U595, STM32U599, STM32U5A5 and STM32U5A9 |
| `full`    | All of them                                                          |

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
