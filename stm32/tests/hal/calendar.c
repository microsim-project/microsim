// The RTC passes midnight on the 28th of February of a leap year. The CRC sums
// 32 words, by the default polynomial and by another. The window watchdog takes a
// refresh, and then resets the chip. By ES0568 rev 4 erratum 2.7.3 that resets
// the RTC too.
#include "bench.h"

static RTC_HandleTypeDef rtc;

static void show(const char *name) {
    RTC_TimeTypeDef time;
    RTC_DateTypeDef date;
    // The time first, as it holds the date.
    TRY(HAL_RTC_GetTime(&rtc, &time, RTC_FORMAT_BIN));
    TRY(HAL_RTC_GetDate(&rtc, &date, RTC_FORMAT_BIN));
    report(name, ((date.Month * 100 + date.Date) * 100 + time.Hours) * 100 + time.Minutes);
}

static void sum(void) {
    static uint32_t words[32];
    CRC_HandleTypeDef crc = {
        .Instance = CRC,
        .Init = {
            .DefaultPolynomialUse = DEFAULT_POLYNOMIAL_ENABLE,
            .DefaultInitValueUse = DEFAULT_INIT_VALUE_ENABLE,
            .InputDataInversionMode = CRC_INPUTDATA_INVERSION_NONE,
            .OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE,
        },
        .InputDataFormat = CRC_INPUTDATA_FORMAT_WORDS,
    };
    for (unsigned i = 0; i < 32; i++)
        words[i] = 0x01010101 * i;
    __HAL_RCC_CRC_CLK_ENABLE();
    TRY(HAL_CRC_Init(&crc));
    report("crc", HAL_CRC_Calculate(&crc, words, 32));
    // CRC-16/CCITT-FALSE, whose check value is 0x29B1.
    crc.Init.DefaultPolynomialUse = DEFAULT_POLYNOMIAL_DISABLE;
    crc.Init.GeneratingPolynomial = 0x1021;
    crc.Init.CRCLength = CRC_POLYLENGTH_16B;
    crc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
    TRY(HAL_CRC_Init(&crc));
    report("check", HAL_CRC_Calculate(&crc, (uint32_t *)"123456789", 9));
}

int main(void) {
    start();
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
    rtc.Instance = RTC;
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
        __HAL_RCC_CLEAR_RESET_FLAGS();
        report("calendar", __HAL_RTC_IS_CALENDAR_INITIALIZED(&rtc));
        for (;;)
            ;
    }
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
    // A "second" is 128 * 5 cycles of the LSI, 20 ms.
    rtc.Init.HourFormat = RTC_HOURFORMAT_24;
    rtc.Init.AsynchPrediv = 127;
    rtc.Init.SynchPrediv = 4;
    rtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    TRY(HAL_RTC_Init(&rtc));
    RTC_TimeTypeDef time = {.Hours = 23, .Minutes = 59, .Seconds = 58};
    RTC_DateTypeDef date = {
        .WeekDay = RTC_WEEKDAY_WEDNESDAY, .Month = 2, .Date = 28, .Year = 24};
    TRY(HAL_RTC_SetTime(&rtc, &time, RTC_FORMAT_BIN));
    TRY(HAL_RTC_SetDate(&rtc, &date, RTC_FORMAT_BIN));
    show("before");
    HAL_Delay(50);
    show("midnight");
    sum();

    // 63 counts of 4096 cycles of PCLK, 5.4 ms.
    WWDG_HandleTypeDef watchdog = {
        .Instance = WWDG,
        .Init = {
            .Prescaler = WWDG_PRESCALER_1,
            .Window = 0x7F,
            .Counter = 0x7F,
            .EWIMode = WWDG_EWI_DISABLE,
        },
    };
    __HAL_RCC_WWDG_CLK_ENABLE();
    TRY(HAL_WWDG_Init(&watchdog));
    HAL_Delay(3);
    TRY(HAL_WWDG_Refresh(&watchdog));
    HAL_Delay(3);
    say("refreshed\n");
    for (;;)
        ;
}
