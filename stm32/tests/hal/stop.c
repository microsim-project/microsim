// Stop mode at the clock after reset, with PA5 low while it lasts, left by a falling edge on
// PA0 and by the RTC's alarm. The independent watchdog then resets the chip,
// which says so.
#include "bench.h"

static RTC_HandleTypeDef rtc;

void EXTI0_1_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void RTC_IRQHandler(void) {
    HAL_RTC_AlarmIRQHandler(&rtc);
}

static void stop(const char *reason) {
    // RM0490 rev 6 section 26.6 has the USART off in Stop mode.
    __HAL_UART_DISABLE(&console);
    HAL_SuspendTick();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_PWR_EnterSTOPMode(PWR_MAINREGULATOR_ON, PWR_STOPENTRY_WFI);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_ResumeTick();
    __HAL_UART_ENABLE(&console);
    say(reason);
}

int main(void) {
    TRY(HAL_Init());
    start_console();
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
    // It waits for the idle frame that the USART begins with.
    say("ready\n");
    stop("pin\n");

    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_RTC,
        .RTCClockSelection = RCC_RTCCLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));

    __HAL_RCC_RTCAPB_CLK_ENABLE();
    __HAL_RCC_RTC_ENABLE();
#if defined(STM32U545xx)
    // Its interrupt wakes the chip only in autonomous mode: RM0456 rev 7
    // section 11.8.45.
    __HAL_RCC_RTCAPB_CLKAM_ENABLE();
#endif
    // A "second" is 128 * 25 cycles of the LSI, a tenth of one.
    rtc.Instance = RTC;
    rtc.Init.HourFormat = RTC_HOURFORMAT_24;
    rtc.Init.AsynchPrediv = 127;
    rtc.Init.SynchPrediv = 24;
    rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    TRY(HAL_RTC_Init(&rtc));
    HAL_NVIC_EnableIRQ(RTC_IRQn);
    // At each second.
    RTC_AlarmTypeDef alarm = {
        .Alarm = RTC_ALARM_A,
        .AlarmMask = RTC_ALARMMASK_ALL,
        .AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL,
        .AlarmDateWeekDay = 1,
    };
    TRY(HAL_RTC_SetAlarm_IT(&rtc, &alarm, RTC_FORMAT_BIN));
    stop("alarm\n");
    stop("alarm\n");
    TRY(HAL_RTC_DeactivateAlarm(&rtc, RTC_ALARM_A));

    IWDG_HandleTypeDef watchdog = {
        .Instance = IWDG,
        .Init = {.Prescaler = IWDG_PRESCALER_32, .Reload = 20, .Window = IWDG_WINDOW_DISABLE},
    };
    TRY(HAL_IWDG_Init(&watchdog));
    TRY(HAL_IWDG_Refresh(&watchdog));
    say("dog\n");
    for (;;)
        ;
}
