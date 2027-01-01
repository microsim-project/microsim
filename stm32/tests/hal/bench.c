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
#if defined(GPIOF)
    else if (port == GPIOF)
        __HAL_RCC_GPIOF_CLK_ENABLE();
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

void setup_dma(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
               uint32_t request) {
#if defined(STM32U5)
    __HAL_RCC_GPDMA1_CLK_ENABLE();
    int sends = direction == DMA_MEMORY_TO_PERIPH;
    *dma = (DMA_HandleTypeDef){
        .Instance = channel,
        .Init = {
            .Request = request,
            .BlkHWRequest = DMA_BREQ_SINGLE_BURST,
            .Direction = direction,
            .SrcInc = sends ? DMA_SINC_INCREMENTED : DMA_SINC_FIXED,
            .DestInc = sends ? DMA_DINC_FIXED : DMA_DINC_INCREMENTED,
            .SrcDataWidth = DMA_SRC_DATAWIDTH_BYTE,
            .DestDataWidth = DMA_DEST_DATAWIDTH_BYTE,
            .Priority = DMA_HIGH_PRIORITY,
            .SrcBurstLength = 1,
            .DestBurstLength = 1,
            .TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0,
            .TransferEventMode = DMA_TCEM_BLOCK_TRANSFER,
            .Mode = DMA_NORMAL,
        },
    };
#else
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
#endif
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
#elif defined(STM32U5)
    // A VCO of 320 MHz, which needs the booster, and 160 MHz from output R.
    RCC_OscInitTypeDef oscillator = {
#if defined(STM32U5A5xx)
        .OscillatorType = RCC_OSCILLATORTYPE_HSE,
        .HSEState = RCC_HSE_ON,
#else
        .OscillatorType = RCC_OSCILLATORTYPE_MSI,
        .MSIState = RCC_MSI_ON,
        .MSICalibrationValue = RCC_MSICALIBRATION_DEFAULT,
        .MSIClockRange = RCC_MSIRANGE_4,
#endif
        .PLL = {
            .PLLState = RCC_PLL_ON,
#if defined(STM32U5A5xx)
            .PLLSource = RCC_PLLSOURCE_HSE,
            .PLLM = 4,
#else
            .PLLSource = RCC_PLLSOURCE_MSI,
            .PLLM = 1,
#endif
            .PLLMBOOST = RCC_PLLMBOOST_DIV1,
            .PLLN = 80,
            .PLLP = 2,
            .PLLQ = 2,
            .PLLR = 2,
            .PLLRGE = RCC_PLLVCIRANGE_0,
        },
    };
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_PCLK1 |
                     RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_PCLK3,
        .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
        .APB1CLKDivider = RCC_HCLK_DIV1,
        .APB2CLKDivider = RCC_HCLK_DIV1,
        .APB3CLKDivider = RCC_HCLK_DIV1,
    };
    const uint32_t latency = FLASH_LATENCY_4;
    __HAL_RCC_PWR_CLK_ENABLE();
    TRY(HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1));
#endif
#if !defined(STM32U5)
    __HAL_FLASH_SET_LATENCY(latency);
#endif
    TRY(HAL_RCC_OscConfig(&oscillator));
#if defined(STM32U5A5xx)
    // "the maximum system frequency increase or decrease in the VOS range 1 is
    // 80 MHz": RM0456 rev 7 section 10.5.4. The HAL leaves that to its user.
    clock.AHBCLKDivider = RCC_SYSCLK_DIV2;
    TRY(HAL_RCC_ClockConfig(&clock, latency));
    HAL_Delay(1);
    clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
#endif
    TRY(HAL_RCC_ClockConfig(&clock, latency));
    EXPECT(HAL_RCC_GetSysClockFreq() == MHZ * 1000000);
}

void start_console(void) {
#if defined(STM32U5)
    setup(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF8_LPUART1);
    __HAL_RCC_LPUART1_CLK_ENABLE();
    console.Instance = LPUART1;
#else
    setup(GPIOA, GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF1_USART2);
    __HAL_RCC_USART2_CLK_ENABLE();
    console.Instance = USART2;
#endif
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

#if defined(STM32U5)
#if defined(USB_OTG_HS)
void start_usb(void) {
    // The PHY of the OTG_HS runs from the crystal's 16 MHz.
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_USBPHY,
        .UsbPhyClockSelection = RCC_USBPHYCLKSOURCE_HSE,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    HAL_PWREx_EnableVddUSB();
    TRY(HAL_PWREx_EnableUSBHSTranceiverSupply());
    while (!(PWR->VOSR & PWR_VOSR_USBBOOSTRDY))
        ;
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    // PA11 and PA12 stay in analog mode, as RM0456 rev 7 section 10.7.12 has it.
    __HAL_RCC_USB_OTG_HS_CLK_ENABLE();
    __HAL_RCC_USBPHYC_CLK_ENABLE();
    HAL_SYSCFG_SetOTGPHYReferenceClockSelection(SYSCFG_OTG_HS_PHY_CLK_SELECT_1);
    HAL_SYSCFG_EnableOTGPHY(SYSCFG_OTG_HS_PHY_ENABLE);
}
#else
void start_usb(void) {
    RCC_OscInitTypeDef oscillator = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI48,
        .HSI48State = RCC_HSI48_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&oscillator));
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_ICLK,
        .IclkClockSelection = RCC_ICLK_CLKSOURCE_HSI48,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    HAL_PWREx_EnableVddUSB();
    setup(GPIOA, GPIO_PIN_11 | GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF10_USB);
#if defined(USB_DRD_FS)
    __HAL_RCC_USB_FS_CLK_ENABLE();
#else
    __HAL_RCC_USB_CLK_ENABLE();
#endif
}
#endif
#endif
