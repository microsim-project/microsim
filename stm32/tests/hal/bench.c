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
    else if (port == GPIOC)
        __HAL_RCC_GPIOC_CLK_ENABLE();
    else if (port == GPIOF)
        __HAL_RCC_GPIOF_CLK_ENABLE();
    GPIO_InitTypeDef init = {
        .Pin = pins,
        .Mode = mode,
        .Pull = pull,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = alternate,
    };
    HAL_GPIO_Init(port, &init);
}

void setup_dma(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
               uint32_t request) {
    __HAL_RCC_DMA1_CLK_ENABLE();
    *dma = (DMA_HandleTypeDef){
        .Instance = channel,
        .Init = {
            .Request = request,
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
}

static void fastest(void) {
#if defined(STM32C031xx)
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI,
        .HSIState = RCC_HSI_ON,
        .HSIDiv = RCC_HSI_DIV1,
        .HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT,
    };
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1,
        .SYSCLKSource = RCC_SYSCLKSOURCE_HSI,
        .SYSCLKDivider = RCC_SYSCLK_DIV1,
        .AHBCLKDivider = RCC_HCLK_DIV1,
        .APB1CLKDivider = RCC_APB1_DIV1,
    };
    const uint32_t latency = FLASH_LATENCY_1;
#elif defined(STM32G071xx)
    // A VCO of 128 MHz, and 64 MHz from each output.
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI,
        .HSIState = RCC_HSI_ON,
        .HSIDiv = RCC_HSI_DIV1,
        .HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT,
        .PLL = {
            .PLLState = RCC_PLL_ON,
            .PLLSource = RCC_PLLSOURCE_HSI,
            .PLLM = RCC_PLLM_DIV1,
            .PLLN = 8,
            .PLLP = RCC_PLLP_DIV2,
            .PLLQ = RCC_PLLQ_DIV2,
            .PLLR = RCC_PLLR_DIV2,
        },
    };
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1,
        .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1,
    };
    const uint32_t latency = FLASH_LATENCY_2;
#endif
    __HAL_FLASH_SET_LATENCY(latency);
    TRY(HAL_RCC_OscConfig(&oscillator));
    TRY(HAL_RCC_ClockConfig(&clock, latency));
    EXPECT(HAL_RCC_GetSysClockFreq() == MHZ * 1000000);
}

void start_console(void) {
    setup(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_USART2);
    __HAL_RCC_USART2_CLK_ENABLE();
    console.Instance = USART2;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
    console.Init.StopBits = UART_STOPBITS_1;
    console.Init.Parity = UART_PARITY_NONE;
    console.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    console.Init.Mode = UART_MODE_TX_RX;
    console.Init.OverSampling = UART_OVERSAMPLING_16;
    TRY(HAL_UART_Init(&console));
}

void start(void) {
    TRY(HAL_Init());
    fastest();
    start_console();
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
