// The HAL's configuration: all of its drivers that the tests use.
#pragma once

#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED
#define HAL_SPI_MODULE_ENABLED
#define HAL_I2C_MODULE_ENABLED
#define HAL_TIM_MODULE_ENABLED
#define HAL_ADC_MODULE_ENABLED
#define HAL_COMP_MODULE_ENABLED
#define HAL_CRC_MODULE_ENABLED
#define HAL_IWDG_MODULE_ENABLED
#define HAL_LPTIM_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
// The PY32F002A has none of these, and the PY32F003 no LED controller.
#ifndef PY32F002Ax5
#define HAL_DMA_MODULE_ENABLED
#define HAL_RTC_MODULE_ENABLED
#endif
#ifdef PY32F030x8
#define HAL_LED_MODULE_ENABLED
#endif

#define HSI_VALUE 8000000U
#define HSE_VALUE 24000000U
#define HSE_STARTUP_TIMEOUT 200U
#define LSI_VALUE 32768U
#define LSE_VALUE 32768U
#define LSE_STARTUP_TIMEOUT 5000U

#define VDD_VALUE 3300U
#define PRIORITY_HIGHEST 0
#define PRIORITY_HIGH 1
#define PRIORITY_LOW 2
#define PRIORITY_LOWEST 3
#define TICK_INT_PRIORITY PRIORITY_LOWEST
#define USE_RTOS 0
#define PREFETCH_ENABLE 0

#define assert_param(condition) ((void)0)

#include "py32f0xx_hal.h"
#include "py32f0xx_hal_rcc.h"
#include "py32f0xx_hal_gpio.h"
#include "py32f0xx_hal_cortex.h"
#ifdef HAL_DMA_MODULE_ENABLED
#include "py32f0xx_hal_dma.h"
#endif
#include "py32f0xx_hal_flash.h"
#include "py32f0xx_hal_pwr.h"
#include "py32f0xx_hal_uart.h"
#include "py32f0xx_hal_spi.h"
#include "py32f0xx_hal_i2c.h"
#include "py32f0xx_hal_tim.h"
#include "py32f0xx_hal_adc.h"
#include "py32f0xx_hal_comp.h"
#include "py32f0xx_hal_crc.h"
#include "py32f0xx_hal_iwdg.h"
#include "py32f0xx_hal_lptim.h"
#include "py32f0xx_hal_exti.h"
#ifdef HAL_RTC_MODULE_ENABLED
#include "py32f0xx_hal_rtc.h"
#endif
#ifdef HAL_LED_MODULE_ENABLED
#include "py32f0xx_hal_led.h"
#endif
