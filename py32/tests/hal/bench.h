// What the programs share: the HAL, a console on USART1 and checks.
#pragma once

#include "py32f0xx_hal.h"

// Stop with the line's number on the console unless the HAL returns HAL_OK.
#define TRY(call) EXPECT((call) == HAL_OK)
// The same unless `condition` holds.
#define EXPECT(condition) \
    do { \
        if (!(condition)) \
            fail(__LINE__); \
    } while (0)

// The console: USART1 at 115200 Bd, on PA2 and PA3 (PA3 and PA2 on the
// PY32F002B).
extern UART_HandleTypeDef console;

// HAL_Init, the fastest clock that the chip makes itself, and the console.
void start(void);
void say(const char *text);
// `name`, a space, `value` in decimal and a new line.
void report(const char *name, uint32_t value);
void fail(uint32_t line) __attribute__((noreturn));
// Wait for `flag`, which an interrupt sets, for up to 100 ms, and clear it.
#define AWAIT(flag) \
    do { \
        for (uint32_t since = HAL_GetTick(); !(flag);) \
            EXPECT(HAL_GetTick() - since < 100); \
        (flag) = 0; \
    } while (0)

// Set up `pins` of `port`, whose clock this enables.
void setup(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint32_t alternate);

#ifdef HAL_DMA_MODULE_ENABLED
// Set up a channel for one byte at a time between a buffer and `request`, one
// of DMA_CHANNEL_MAP_*.
void setup_dma(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
               uint32_t request);
#endif
