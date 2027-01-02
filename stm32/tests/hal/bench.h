// What the programs share: the HAL, a console on PA2 and PA3, and checks.
#pragma once

#if defined(STM32C031xx)
#include "stm32c0xx_hal.h"
// SYSCLK, HCLK and PCLK in MHz: the HSI's 48.
#define MHZ 48
#elif defined(STM32G071xx)
#include "stm32g0xx_hal.h"
// SYSCLK, HCLK and PCLK in MHz: HSI16 through the PLL.
#define MHZ 64
// The G071 shares the RTC's interrupt with TAMP.
#define RTC_IRQn RTC_TAMP_IRQn
#define RTC_IRQHandler RTC_TAMP_IRQHandler
#elif defined(STM32U5)
#include "stm32u5xx_hal.h"
// SYSCLK, HCLK and the PCLKs in MHz: the MSIS's 4 through PLL1, or the 16 of the
// crystal of the boards that have the larger chips.
#define MHZ 160
#if defined(STM32U5A5xx) || defined(STM32U5A9xx)
#define HAS_CRYSTAL
#endif
// What the U5 has in other places, by the names of the C031 and the G071.
#define GPIO_AF1_USART1 GPIO_AF7_USART1
#define GPIO_AF0_SPI1 GPIO_AF5_SPI1
#define GPIO_AF6_I2C1 GPIO_AF4_I2C1
#undef GPIO_AF2_TIM1
#define GPIO_AF2_TIM1 GPIO_AF1_TIM1
#define GPIO_AF1_TIM3 GPIO_AF2_TIM3
#define EXTI0_1_IRQn EXTI0_IRQn
#define EXTI0_1_IRQHandler EXTI0_IRQHandler
#define EXTI2_3_IRQn EXTI3_IRQn
#define EXTI2_3_IRQHandler EXTI3_IRQHandler
#define EXTI4_15_IRQn EXTI12_IRQn
#define EXTI4_15_IRQHandler EXTI12_IRQHandler
#define DMA1_Channel1 GPDMA1_Channel1
#define DMA1_Channel1_IRQn GPDMA1_Channel1_IRQn
#define DMA1_Channel1_IRQHandler GPDMA1_Channel1_IRQHandler
#define DMA1_Channel2 GPDMA1_Channel2
#define DMA1_Channel2_3_IRQn GPDMA1_Channel2_IRQn
#define DMA1_Channel2_3_IRQHandler GPDMA1_Channel2_IRQHandler
#define DMA_REQUEST_USART1_TX GPDMA1_REQUEST_USART1_TX
#define DMA_REQUEST_USART1_RX GPDMA1_REQUEST_USART1_RX
#define DMA_REQUEST_SPI1_TX GPDMA1_REQUEST_SPI1_TX
#define DMA_REQUEST_SPI1_RX GPDMA1_REQUEST_SPI1_RX
#define DMA_REQUEST_I2C1_TX GPDMA1_REQUEST_I2C1_TX
#define DMA_REQUEST_I2C1_RX GPDMA1_REQUEST_I2C1_RX
// The USB on PA11 and PA12, its interrupt and its PHY by the HAL's number.
#if defined(USB_DRD_FS)
#define USB_PORT USB_DRD_FS
#define USB_PORT_IRQn USB_IRQn
#define USB_PORT_IRQHandler USB_IRQHandler
#define USB_PORT_PHY PCD_PHY_EMBEDDED
#elif defined(USB_OTG_HS)
#define USB_PORT USB_OTG_HS
#define USB_PORT_IRQn OTG_HS_IRQn
#define USB_PORT_IRQHandler OTG_HS_IRQHandler
#define USB_PORT_PHY PCD_PHY_UTMI
#else
#define USB_PORT USB_OTG_FS
#define USB_PORT_IRQn OTG_FS_IRQn
#define USB_PORT_IRQHandler OTG_FS_IRQHandler
#define USB_PORT_PHY PCD_PHY_EMBEDDED
#endif
#endif

// Stop with the line's number on the console unless the HAL returns HAL_OK.
#define TRY(call) EXPECT((call) == HAL_OK)
// The same unless `condition` holds.
#define EXPECT(condition) \
    do { \
        if (!(condition)) \
            fail(__LINE__); \
    } while (0)

// The console at 115200 Bd: USART2, or LPUART1 on the U5, as the U545 has none.
extern UART_HandleTypeDef console;

// HAL_Init, the clock at MHZ, and the console.
void start(void);
// The console alone.
void start_console(void);
#if defined(STM32U5)
// The supply, the clocks and the pins of the USB.
void start_usb(void);
#endif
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

// Set up a channel for one byte at a time between a buffer and `request`, one
// of DMA_REQUEST_*.
void setup_dma(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
               uint32_t request);
