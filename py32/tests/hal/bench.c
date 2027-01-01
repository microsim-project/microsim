#include "bench.h"

#include <stddef.h>

UART_HandleTypeDef console;

// The linker takes these for copies of structs.
void *memset(void *to, int value, size_t count) {
    for (volatile uint8_t *at = to; count--;)
        *at++ = value;
    return to;
}

void *memcpy(void *restrict to, const void *restrict from, size_t count) {
    volatile uint8_t *at = to;
    for (const uint8_t *next = from; count--;)
        *at++ = *next++;
    return to;
}

int memcmp(const void *left, const void *right, size_t count) {
    for (const uint8_t *a = left, *b = right; count--; a++, b++)
        if (*a != *b)
            return *a - *b;
    return 0;
}

void SysTick_Handler(void) {
    HAL_IncTick();
}

void setup(GPIO_TypeDef *port, uint32_t pins, uint32_t mode, uint32_t pull, uint32_t alternate) {
    if (port == GPIOA)
        __HAL_RCC_GPIOA_CLK_ENABLE();
    else if (port == GPIOB)
        __HAL_RCC_GPIOB_CLK_ENABLE();
#ifdef GPIOC
    else if (port == GPIOC)
        __HAL_RCC_GPIOC_CLK_ENABLE();
#endif
#if !defined(PY32F002Bx5) && !defined(PY32L020x5)
    else if (port == LAST_PORT)
        LAST_PORT_CLK_ENABLE();
#endif
    GPIO_InitTypeDef init = {
        .Pin = pins,
        .Mode = mode,
        .Pull = pull,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = alternate,
    };
    HAL_GPIO_Init(port, &init);
}

#ifdef HAL_DMA_MODULE_ENABLED
void setup_dma(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
               uint32_t request) {
    __HAL_RCC_DMA_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    *dma = (DMA_HandleTypeDef){
        .Instance = channel,
        .Init = {
            .Direction = direction,
            .PeriphInc = DMA_PINC_DISABLE,
            .MemInc = DMA_MINC_ENABLE,
            .PeriphDataAlignment = DMA_PDATAALIGN_BYTE,
            .MemDataAlignment = DMA_MDATAALIGN_BYTE,
            .Mode = DMA_NORMAL,
            .Priority = DMA_PRIORITY_HIGH,
        },
    };
    TRY(HAL_DMA_Init(dma));
    HAL_DMA_ChannelMap(dma, request);
}
#endif

// 72 MHz from the PLL on the PY32F031, F032 and F040 and the PY32L090, 48 MHz on others,
// from the HSI on the PY32L020, or the HSI at 24 MHz without a PLL.
static void fastest(void) {
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI,
        .HSIState = RCC_HSI_ON,
#ifdef RCC_HSI_DIV1
        .HSIDiv = RCC_HSI_DIV1,
#endif
#if defined(PY32L020x5)
        .HSICalibrationValue = RCC_HSICALIBRATION_48MHz,
#elif defined(PY32F032x8) || defined(PY32L090xC)
        .HSICalibrationValue = RCC_HSICALIBRATION_8MHz,
#else
        .HSICalibrationValue = RCC_HSICALIBRATION_24MHz,
#endif
#ifdef RCC_PLL_SUPPORT
        .PLL = {
            .PLLState = RCC_PLL_ON,
            .PLLSource = RCC_PLLSOURCE_HSI,
#ifdef PLL_MULTIPLIER
            .PLLMUL = PLL_MULTIPLIER,
#endif
        },
#endif
    };
    TRY(HAL_RCC_OscConfig(&oscillator));
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1,
    };
#if defined(PY32F040xB) || defined(PY32F040ExB) || defined(PY32F031x8) \
    || defined(PY32F032x8) || defined(PY32L090xC)
    // PCLK at 36 MHz is the fastest that the PY32F040's I2C works at.
    clock.APB1CLKDivider = PCLK_DIVIDER;
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_2));
    EXPECT(HAL_RCC_GetSysClockFreq() == 72000000);
#elif defined(RCC_PLL_SUPPORT)
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_1));
    EXPECT(HAL_RCC_GetSysClockFreq() == 48000000);
#elif defined(PY32L020x5)
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_HSISYS;
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_1));
    EXPECT(HAL_RCC_GetSysClockFreq() == 48000000);
#else
    clock.SYSCLKSource = RCC_SYSCLKSOURCE_HSISYS;
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_0));
    EXPECT(HAL_RCC_GetSysClockFreq() == 24000000);
#endif
}

void start(void) {
    TRY(HAL_Init());
    fastest();
    setup(CONSOLE_PORT, CONSOLE_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, CONSOLE_AF);
    CONSOLE_CLK_ENABLE();
    console.Instance = CONSOLE;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
    console.Init.StopBits = UART_STOPBITS_1;
    console.Init.Parity = UART_PARITY_NONE;
#if !defined(PY32F032x8) && !defined(PY32L090xC)
    console.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    console.Init.Mode = UART_MODE_TX_RX;
#endif
#ifdef UART_OVERSAMPLING_16
    console.Init.OverSampling = UART_OVERSAMPLING_16;
#endif
    TRY(HAL_UART_Init(&console));
}

void say(const char *text) {
    uint16_t length = 0;
    while (text[length])
        length++;
    HAL_UART_Transmit(&console, (uint8_t *)text, length, 100);
}

void report(const char *name, uint32_t value) {
    char text[12], *at = text + sizeof text;
    *--at = 0;
    do {
        *--at = '0' + value % 10;
        value /= 10;
    } while (value);
    say(name);
    say(" ");
    say(at);
    say("\n");
}

void fail(uint32_t line) {
    // The console may not work yet: the test then sees that nothing came.
    if (console.Instance)
        report("failed at line", line);
    for (;;)
        ;
}
