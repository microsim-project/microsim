/* The low-power timers. UTICK toggles PIO1_6 every 500 us, the OS event timer
 * PIO1_4 every 328 counts at 32.768 kHz, and the wake-up timer of the RTC
 * PIO1_7 every 25 counts at 1.024 kHz. The watchdog's warning has it fed, until
 * the RTC's alarm after two seconds. Then it resets the chip, and the program
 * finds out why and raises PIO1_5 instead. */

#include <fsl_ostimer.h>
#include <fsl_rtc.h>
#include <fsl_utick.h>
#include <fsl_wwdt.h>

#include "board.h"

#define OS_COUNTS 328
#define WAKE_COUNTS 25

static volatile bool fed = true;
static uint64_t match;

static void utick_due(void) {
    GPIO_PortToggle(GPIO, 1, 1 << 6);
}

static void match_due(void) {
    GPIO_PortToggle(GPIO, 1, 1 << 4);
    match += OS_COUNTS;
    OSTIMER_SetMatchValue(OSTIMER, match, match_due);
}

void RTC_IRQHandler(void) {
    const uint32_t flags = RTC_GetStatusFlags(RTC);
    RTC_ClearStatusFlags(RTC, flags);
    if (flags & kRTC_WakeupFlag) {
        GPIO_PortToggle(GPIO, 1, 1 << 7);
        RTC_SetWakeupCount(RTC, WAKE_COUNTS);
    }
    if (flags & kRTC_AlarmFlag) {
        fed = false;
    }
}

void WDT_BOD_IRQHandler(void) {
    if (fed) {
        WWDT_Refresh(WWDT);
    }
    WWDT_ClearStatusFlags(WWDT, kWWDT_WarningFlag);
}

static void rtc_start(void) {
    CLOCK_AttachClk(kFRO32K_to_OSC32K);
    RTC_Init(RTC);
    RTC_StopTimer(RTC);
    const rtc_datetime_t now = {2026, 12, 31, 23, 59, 59}, alarm = {2027, 1, 1, 0, 0, 1};
    RTC_SetDatetime(RTC, &now);
    RTC_StartTimer(RTC);
    RTC_SetAlarm(RTC, &alarm);
    RTC_EnableInterrupts(RTC, kRTC_AlarmInterruptEnable | kRTC_WakeupInterruptEnable);
    EnableIRQ(RTC_IRQn);
    RTC_EnableWakeupTimer(RTC, true);
    RTC_SetWakeupCount(RTC, WAKE_COUNTS);
}

/* Counts of 4 us: a time-out after 20 ms, with the warning 2 ms before it. */
static void watchdog_start(void) {
    CLOCK_SetClkDiv(kCLOCK_DivWdtClk, 1, false);
    wwdt_config_t config;
    WWDT_GetDefaultConfig(&config);
    config.clockFreq_Hz = 1000000;
    config.timeoutValue = 5000;
    config.warningValue = 500;
    config.windowValue = 1000;
    config.enableWatchdogReset = true;
    config.enableWatchdogProtect = true;
    WWDT_Init(WWDT, &config);
    EnableIRQ(WDT_BOD_IRQn);
}

int main(void) {
    clock_init();
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 1);
    for (uint32_t pin = 4; pin < 8; pin++) {
        GPIO_PinInit(GPIO, 1, pin, &low);
    }

    CLOCK_EnableClock(kCLOCK_Wwdt);
    if (WWDT_GetStatusFlags(WWDT) & kWWDT_TimeoutFlag) {
        GPIO_PinWrite(GPIO, 1, 5, 1);
        while (true) {
            __WFI();
        }
    }

    rtc_start();
    OSTIMER_Init(OSTIMER);
    match = OSTIMER_GetCurrentTimerValue(OSTIMER) + OS_COUNTS;
    OSTIMER_SetMatchValue(OSTIMER, match, match_due);
    /* The driver does not turn its clock on. */
    SYSCON->CLOCK_CTRL |= SYSCON_CLOCK_CTRL_FRO1MHZ_UTICK_ENA_MASK;
    UTICK_Init(UTICK0);
    UTICK_SetTick(UTICK0, kUTICK_Repeat, 500 - 1, utick_due);
    watchdog_start();
    while (true) {
        __WFI();
    }
}
