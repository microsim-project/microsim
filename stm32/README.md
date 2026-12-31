# microsim-stm32

ST's STM32 microcontrollers for Microsim: the STM32C031, STM32G071, STM32F303,
STM32F411, STM32U535 and STM32U545. Of the STM32F411, the STM32U535 and the
STM32U545, only some peripherals have a model.

A peripheral that is not modelled stops the run with a fault that names it when
the firmware touches it.

The STM32U535 and the STM32U545 need the feature `stm32u5`, which is off by
default.

This crate is part of [Microsim](https://github.com/microsim-project/microsim).
To simulate a chip or a board, depend on
[`microsim`](https://crates.io/crates/microsim), which re-exports it.
