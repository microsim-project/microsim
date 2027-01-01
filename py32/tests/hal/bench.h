// What the programs share: the HAL, a console and checks.
#pragma once

#if defined(PY32L020x5) || defined(PY32L090xC)
#include "py32l0xx_hal.h"
#else
#include "py32f0xx_hal.h"
#endif

// Stop with the line's number on the console unless the HAL returns HAL_OK.
#define TRY(call) EXPECT((call) == HAL_OK)
// The same unless `condition` holds.
#define EXPECT(condition) \
    do { \
        if (!(condition)) \
            fail(__LINE__); \
    } while (0)

// The PY32F040's HAL has other names for some of the same.
#if defined(PY32F040xB) || defined(PY32F040ExB)
#define DMA_CHANNEL_MAP_USART1_TX DMA_CHANNEL_MAP_USART1_WR
#define DMA_CHANNEL_MAP_USART1_RX DMA_CHANNEL_MAP_USART1_RD
#define DMA_CHANNEL_MAP_SPI1_TX DMA_CHANNEL_MAP_SPI1_WR
#define DMA_CHANNEL_MAP_SPI1_RX DMA_CHANNEL_MAP_SPI1_RD
#define DMA_CHANNEL_MAP_I2C_TX DMA_CHANNEL_MAP_I2C1_WR
#define DMA_CHANNEL_MAP_I2C_RX DMA_CHANNEL_MAP_I2C1_RD
#define GPIO_AF6_I2C GPIO_AF1_I2C1
#define I2C I2C1
#undef __HAL_RCC_I2C_CLK_ENABLE
#define __HAL_RCC_I2C_CLK_ENABLE __HAL_RCC_I2C1_CLK_ENABLE
#define LPTIM1_IRQn TIM6_LPTIM1_IRQn
#define LPTIM1_IRQHandler TIM6_LPTIM1_IRQHandler
#define CONSOLE_PINS (GPIO_PIN_9 | GPIO_PIN_10)
#define PLL_MULTIPLIER RCC_PLL_MUL3
#define PCLK_DIVIDER RCC_HCLK_DIV2
#ifdef PY32F040ExB
// The E's reference has 2.5 V in place of 2.66 V, its RTC has no clock gate, and
// TIM3 is its TIM15's internal trigger 1.
#define VREFBUF ADC_VREFBUF_2P5V
#define TIM15_TRIGGER TIM_TS_ITR1
#define __HAL_RCC_RTCAPB_CLK_ENABLE()
#else
#define VREFBUF ADC_VREFBUF_2P66V
#define TIM15_TRIGGER TIM_TS_ITR2
#endif
#elif defined(PY32F072xB) || defined(PY32F072ExB)
#define CONSOLE_PINS (GPIO_PIN_9 | GPIO_PIN_10)
#define PLL_MULTIPLIER RCC_PLL_MUL2
#elif defined(PY32F031x8)
#define DMA_CHANNEL_MAP_I2C_TX DMA_CHANNEL_MAP_I2C1_TX
#define DMA_CHANNEL_MAP_I2C_RX DMA_CHANNEL_MAP_I2C1_RX
#define GPIO_AF6_I2C GPIO_AF6_I2C1
#define __HAL_RCC_I2C_CLK_ENABLE __HAL_RCC_I2C1_CLK_ENABLE
#define CONSOLE_PINS (GPIO_PIN_2 | GPIO_PIN_3)
#define PLL_MULTIPLIER RCC_PLL_MUL3
#define PCLK_DIVIDER RCC_HCLK_DIV1
#elif defined(PY32F032x8)
#include "py32f032_names.h"
#elif defined(PY32L090xC)
#include "py32l090_names.h"
#else
#define CONSOLE_PINS (GPIO_PIN_2 | GPIO_PIN_3)
#endif

// The console of the PY32F032 and the PY32L090 is their UART1.
#ifndef CONSOLE
#define CONSOLE USART1
#define CONSOLE_AF GPIO_AF1_USART1
#define CONSOLE_CLK_ENABLE __HAL_RCC_USART1_CLK_ENABLE
#define CONSOLE_IRQn USART1_IRQn
#define CONSOLE_IRQHandler USART1_IRQHandler
#define CONSOLE_DMA_TX DMA_CHANNEL_MAP_USART1_TX
#define CONSOLE_DMA_RX DMA_CHANNEL_MAP_USART1_RX
#endif

#ifndef CONSOLE_PORT
#define CONSOLE_PORT GPIOA
#endif

// The last port of those with more than ports A to C.
#ifndef LAST_PORT
#define LAST_PORT GPIOF
#define LAST_PORT_CLK_ENABLE __HAL_RCC_GPIOF_CLK_ENABLE
#endif

// The pins of SPI1, and those of the I2C, on port B.
#ifndef SPI1_PORT
#define SPI1_PORT GPIOA
#define SPI1_NSS GPIO_PIN_4
#define SPI1_SCK GPIO_PIN_5
#define SPI1_MISO GPIO_PIN_6
#define SPI1_MOSI GPIO_PIN_7
#define SPI1_AF GPIO_AF0_SPI1
#endif
#ifndef I2C_BUS_PINS
#define I2C_BUS_PINS (GPIO_PIN_6 | GPIO_PIN_7)
#endif

// What a CRC_HandleTypeDef needs beside its instance.
#ifndef CRC_DEFAULTS
#define CRC_DEFAULTS
#endif

// The regulator in Stop mode, for HAL_PWR_EnterSTOPMode.
#ifndef STOP_REGULATOR
#define STOP_REGULATOR PWR_LOWPOWERREGULATOR_ON
#endif

// The console: at 115200 Bd, on PA2 and PA3 (PA3 and PA2 on the
// PY32F002B and the PY32L020, PA9 and PA10 on the PY32F040 and the PY32F072, PB14 and PB13
// on the PY32L090).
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
