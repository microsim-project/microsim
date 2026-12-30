// The configuration of the PY32F072-E's HAL: all of its drivers that the test
// uses.
#pragma once

#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_UART_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_CAN_MODULE_ENABLED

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

#include "py32f072e_hal_rcc.h"
#include "py32f072e_hal_exti.h"
#include "py32f072e_hal_gpio.h"
#include "py32f072e_hal_cortex.h"
#include "py32f072e_hal_dma.h"
#include "py32f072e_hal_flash.h"
#include "py32f072e_hal_pwr.h"
#include "py32f072e_hal_uart.h"
#include "py32f072e_hal_can.h"
