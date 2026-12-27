// The G071's RTC and TAMP, on the LSI, with a "second" of a tenth of one. The
// wakeup timer interrupts every 10 ms and alarm B every second. A falling edge
// on TAMP_IN2, PA0, erases the backup registers.
#include "bench.h"

static RTC_HandleTypeDef rtc;
static volatile uint32_t wakeups, alarms, tampered;

void RTC_TAMP_IRQHandler(void) {
    HAL_RTC_AlarmIRQHandler(&rtc);
    HAL_RTCEx_WakeUpTimerIRQHandler(&rtc);
    HAL_RTCEx_TamperIRQHandler(&rtc);
}

void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *of) {
    (void)of;
    wakeups++;
}

void HAL_RTCEx_AlarmBEventCallback(RTC_HandleTypeDef *of) {
    (void)of;
    alarms++;
}

void HAL_RTCEx_Tamper2EventCallback(RTC_HandleTypeDef *of) {
    (void)of;
    tampered = 1;
}

int main(void) {
    start();
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_RTC,
        .RTCClockSelection = RCC_RTCCLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    __HAL_RCC_RTC_ENABLE();
    // A "second" is 128 * 25 cycles of the LSI.
    rtc.Instance = RTC;
    rtc.Init.HourFormat = RTC_HOURFORMAT_24;
    rtc.Init.AsynchPrediv = 127;
    rtc.Init.SynchPrediv = 24;
    rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    TRY(HAL_RTC_Init(&rtc));
    HAL_NVIC_EnableIRQ(RTC_TAMP_IRQn);

    // 20 cycles of the LSI divided by 16.
    TRY(HAL_RTCEx_SetWakeUpTimer_IT(&rtc, 19, RTC_WAKEUPCLOCK_RTCCLK_DIV16));
    RTC_AlarmTypeDef alarm = {
        .Alarm = RTC_ALARM_B,
        .AlarmMask = RTC_ALARMMASK_ALL,
        .AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL,
        .AlarmDateWeekDay = 1,
    };
    TRY(HAL_RTC_SetAlarm_IT(&rtc, &alarm, RTC_FORMAT_BIN));
    wakeups = alarms = 0;
    HAL_Delay(250);
    TRY(HAL_RTCEx_DeactivateWakeUpTimer(&rtc));
    TRY(HAL_RTC_DeactivateAlarm(&rtc, RTC_ALARM_B));
    report("wakeups", wakeups);
    report("alarms", alarms);

    HAL_RTCEx_BKUPWrite(&rtc, RTC_BKP_DR4, 0xB0B0);
    report("backup", HAL_RTCEx_BKUPRead(&rtc, RTC_BKP_DR4));
    RTC_TamperTypeDef tamper = {
        .Tamper = RTC_TAMPER_2,
        .Trigger = RTC_TAMPERTRIGGER_FALLINGEDGE,
        .NoErase = RTC_TAMPER_ERASE_BACKUP_ENABLE,
        .MaskFlag = RTC_TAMPERMASK_FLAG_DISABLE,
        .Filter = RTC_TAMPERFILTER_DISABLE,
        .SamplingFrequency = RTC_TAMPERSAMPLINGFREQ_RTCCLK_DIV32768,
        .PrechargeDuration = RTC_TAMPERPRECHARGEDURATION_1RTCCLK,
        .TamperPullUp = RTC_TAMPER_PULLUP_ENABLE,
        .TimeStampOnTamperDetection = RTC_TIMESTAMPONTAMPERDETECTION_DISABLE,
    };
    TRY(HAL_RTCEx_SetTamper_IT(&rtc, &tamper));
    say("tamper\n");
    AWAIT(tampered);
    report("erased", HAL_RTCEx_BKUPRead(&rtc, RTC_BKP_DR4));
    for (;;)
        ;
}
