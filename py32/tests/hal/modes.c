// The PY32L090 with little power, from the HSI's 8 MHz, with PA5 low in each Stop
// mode. A falling edge on PA0 ends Stop 0, LPTIM1 Stop 1, the RTC's wake-up timer
// Stop 2 and its alarm Stop 3. Then PA5 toggles every 3 ms in low-power run mode on
// the MSI. The independent watchdog resets the chip, which goes to Standby mode until
// PA1 rises.
#include "bench.h"

static LPTIM_HandleTypeDef lptim;
static RTC_HandleTypeDef rtc;

void EXTI0_1_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void TIM6_DAC_LPTIM1_IRQHandler(void) {
    HAL_LPTIM_IRQHandler(&lptim);
}

void RTC_TAMP_IRQHandler(void) {
    HAL_RTCEx_WakeUpTimerIRQHandler(&rtc);
    HAL_RTC_AlarmIRQHandler(&rtc);
}

static void console_start(void) {
    setup(CONSOLE_PORT, CONSOLE_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, CONSOLE_AF);
    CONSOLE_CLK_ENABLE();
    console.Instance = CONSOLE;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
    TRY(HAL_UART_Init(&console));
}

static void stop(void (*enter)(uint32_t, uint8_t), const char *reason) {
    HAL_SuspendTick();
    HAL_PWREx_SetWakeupFlashDelay(PWR_WAKEUP_FLASH_DELAY_5US);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    enter(PWR_DEEPLOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_ResumeTick();
    // Stop 2 and Stop 3 switch the UART off.
    console_start();
    say(reason);
}

static void standby(void) {
    say("standby\n");
    // PD13 is NRST, which needs its pull-up.
    HAL_PWREx_EnablePullUpPullDownConfig();
    TRY(HAL_PWREx_EnableGPIOPullUp(PWR_GPIO_D, PWR_GPIO_BIT_13));
    HAL_PWR_DisableWakeUpPin(PWR_WAKEUP_PIN4);
    __HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
    HAL_PWR_EnableWakeUpPin(PWR_WAKEUP_PIN4_HIGH);
    HAL_SuspendTick();
    HAL_PWR_EnterSTANDBYMode(PWR_DEEPLOWPOWERREGULATOR_ON);
    fail(__LINE__);
}

static void low_speed_clock(void) {
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_LPTIM1 | RCC_PERIPHCLK_RTC,
        .Lptim1ClockSelection = RCC_LPTIM1CLKSOURCE_LSI,
        .RTCClockSelection = RCC_RTCCLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));
}

static void stop_for_lptim(void) {
    EXTI_HandleTypeDef exti;
    EXTI_ConfigTypeDef line = {.Line = EXTI_LINE_27, .Mode = EXTI_MODE_INTERRUPT};
    __HAL_RCC_LPTIM1_CLK_ENABLE();
    lptim.Instance = LPTIM1;
    lptim.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
    lptim.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV32;
    lptim.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
    lptim.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
    lptim.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    TRY(HAL_LPTIM_Init(&lptim));
    HAL_NVIC_EnableIRQ(TIM6_DAC_LPTIM1_IRQn);
    TRY(HAL_EXTI_SetConfigLine(&exti, &line));
    TRY(HAL_LPTIM_Counter_Start_IT(&lptim, 51 - 1));
    stop(HAL_PWREx_EnterSTOP1Mode, "lptim\n");
    TRY(HAL_LPTIM_Counter_Stop_IT(&lptim));
    HAL_NVIC_DisableIRQ(TIM6_DAC_LPTIM1_IRQn);
}

static void stop_for_rtc(void) {
    __HAL_RCC_RTC_ENABLE();
    rtc.Instance = RTC;
    rtc.Init.HourFormat = RTC_HOURFORMAT_24;
    // A "second" is a tenth of one.
    rtc.Init.AsynchPrediv = 128 - 1;
    rtc.Init.SynchPrediv = 26 - 1;
    rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    TRY(HAL_RTC_Init(&rtc));
    HAL_NVIC_EnableIRQ(RTC_TAMP_IRQn);
    // At 2048 Hz.
    TRY(HAL_RTCEx_SetWakeUpTimer_IT(&rtc, 103 - 1, RTC_WAKEUPCLOCK_RTCCLK_DIV16));
    stop(HAL_PWREx_EnterSTOP2Mode, "timer\n");
    TRY(HAL_RTCEx_DeactivateWakeUpTimer(&rtc));

    RTC_DateTypeDef date;
    RTC_AlarmTypeDef alarm = {
        .Alarm = RTC_ALARM_A,
        .AlarmMask = RTC_ALARMMASK_DATEWEEKDAY | RTC_ALARMMASK_HOURS | RTC_ALARMMASK_MINUTES,
        .AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL,
        .AlarmDateWeekDay = 1,
    };
    TRY(HAL_RTC_GetTime(&rtc, &alarm.AlarmTime, RTC_FORMAT_BIN));
    TRY(HAL_RTC_GetDate(&rtc, &date, RTC_FORMAT_BIN));
    alarm.AlarmTime.Seconds += 2;
    TRY(HAL_RTC_SetAlarm_IT(&rtc, &alarm, RTC_FORMAT_BIN));
    stop(HAL_PWREx_EnterSTOP3Mode, "alarm\n");
}

static void system_clock(uint32_t source) {
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK,
        .SYSCLKSource = source,
    };
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_0));
}

static void run_on_the_msi(void) {
    RCC_OscInitTypeDef msi = {
        .OscillatorType = RCC_OSCILLATORTYPE_MSI,
        .MSIState = RCC_MSI_ON,
        .MSIDiv = RCC_MSI_DIV1,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&msi));
    system_clock(RCC_SYSCLKSOURCE_MSISYS);
    // It selects the mode before the regulator, which is still that of Stop mode.
    HAL_PWREx_SetVoltageRegulatorMode(PWR_MAINREGULATOR_ON);
    HAL_PWREx_EnterLowPowerRunMode(PWR_LOWPOWERREGULATOR_ON);
    for (int i = 0; i < 6; i++) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        HAL_Delay(2); // It waits for a tick more.
    }
    TRY(HAL_PWREx_ExitLowPowerRunMode());
    system_clock(RCC_SYSCLKSOURCE_HSISYS);
    say("run\n");
}

int main(void) {
    // Not start(), as Stop mode needs the HSI's 8 MHz.
    TRY(HAL_Init());
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    console_start();
    if (__HAL_PWR_GET_FLAG(PWR_FLAG_SB)) {
        __HAL_PWR_CLEAR_FLAG(PWR_FLAG_SB);
        EXPECT(__HAL_PWR_GET_FLAG(PWR_FLAG_WU4));
        say("woken\n");
        for (;;)
            ;
    }
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) {
        __HAL_RCC_CLEAR_RESET_FLAGS();
        say("watchdog\n");
        standby();
    }

    setup(GPIOA, GPIO_PIN_5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    setup(GPIOA, GPIO_PIN_0, GPIO_MODE_IT_FALLING, GPIO_PULLUP, 0);
    HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
    say("ready\n");
    stop(HAL_PWREx_EnterSTOP0Mode, "pin\n");
    low_speed_clock();
    stop_for_lptim();
    stop_for_rtc();
    run_on_the_msi();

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
