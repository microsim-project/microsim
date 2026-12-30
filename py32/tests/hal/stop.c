// Stop mode at the HSI's 8 MHz, with PA5 low while it lasts, left by a falling
// edge on PA0, by the LPTIM after 50 ms and by the RTC's alarm. The independent
// watchdog then resets the chip, which says so.
#include "bench.h"

static LPTIM_HandleTypeDef lptim;
static RTC_HandleTypeDef rtc;

void EXTI0_1_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void LPTIM1_IRQHandler(void) {
    HAL_LPTIM_IRQHandler(&lptim);
}

void RTC_IRQHandler(void) {
    HAL_RTC_AlarmIRQHandler(&rtc);
}

static void stop(const char *reason) {
    HAL_SuspendTick();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_PWR_EnterSTOPMode(STOP_REGULATOR, PWR_STOPENTRY_WFI);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_ResumeTick();
    say(reason);
}

int main(void) {
    // Not start(), as the PLL is off after Stop mode.
    TRY(HAL_Init());
    setup(GPIOA, CONSOLE_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, CONSOLE_AF);
    CONSOLE_CLK_ENABLE();
    console.Instance = CONSOLE;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
#ifndef PY32F032x8
    console.Init.Mode = UART_MODE_TX_RX;
#endif
    TRY(HAL_UART_Init(&console));
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        __HAL_RCC_CLEAR_RESET_FLAGS();
        say("watchdog\n");
        for (;;)
            ;
    }

    setup(GPIOA, GPIO_PIN_5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    setup(GPIOA, GPIO_PIN_0, GPIO_MODE_IT_FALLING, GPIO_PULLUP, 0);
    HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    stop("pin\n");

    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_LPTIM | RCC_PERIPHCLK_RTC,
        .LptimClockSelection = RCC_LPTIMCLKSOURCE_LSI,
        .RTCClockSelection = RCC_RTCCLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));

    __HAL_RCC_LPTIM_CLK_ENABLE();
    lptim.Instance = LPTIM;
    lptim.Init.Prescaler = LPTIM_PRESCALER_DIV32;
    lptim.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    TRY(HAL_LPTIM_Init(&lptim));
    HAL_NVIC_EnableIRQ(LPTIM1_IRQn);
    TRY(HAL_LPTIM_SetOnce_Start_IT(&lptim, 50));
    HAL_Delay(1); // ES: ARRM has to be clear for a while before Stop mode.
    stop("lptim\n");
    HAL_NVIC_DisableIRQ(LPTIM1_IRQn);

    __HAL_RCC_RTCAPB_CLK_ENABLE();
    __HAL_RCC_RTC_ENABLE();
    rtc.Instance = RTC;
    rtc.Init.AsynchPrediv = 3276; // A "second" is a tenth of one.
    rtc.Init.OutPut = RTC_OUTPUTSOURCE_NONE;
    TRY(HAL_RTC_Init(&rtc));
    HAL_NVIC_EnableIRQ(RTC_IRQn);
    RTC_AlarmTypeDef alarm = {0};
    TRY(HAL_RTC_GetTime(&rtc, &alarm.AlarmTime, RTC_FORMAT_BIN));
    alarm.AlarmTime.Seconds += 1;
    TRY(HAL_RTC_SetAlarm_IT(&rtc, &alarm, RTC_FORMAT_BIN));
    stop("alarm\n");

    IWDG_HandleTypeDef watchdog = {
        .Instance = IWDG,
        .Init = {.Prescaler = IWDG_PRESCALER_32, .Reload = 20},
    };
    TRY(HAL_IWDG_Init(&watchdog));
    TRY(HAL_IWDG_Refresh(&watchdog));
    say("dog\n");
    for (;;)
        ;
}
