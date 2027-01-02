/* Deep power-down mode, until the alarm of the RTC every second or a rising edge
 * on the wake-up pin 0, PIO1_1. The program is awake for a millisecond each
 * time, with PIO1_4 high. PIO1_5 is high then if the pin has woken the chip,
 * and PIO1_6 if the RTC has. PIO1_7 and PIO1_8 have the number of times, which
 * is in the RAM. */

#include <fsl_rtc.h>

#include "board.h"

/* In RAM_10, which the mode retains. */
#define TIMES (*(volatile uint32_t *)0x20010000)

int main(void) {
    power_device_reset_cause_t cause;
    power_device_boot_mode_t mode;
    uint32_t pins;
    POWER_GetWakeUpCause(&cause, &mode, &pins);
    clock_init();

    if (mode == kBOOT_MODE_LP_DEEP_POWER_DOWN) {
        TIMES++;
        CLOCK_EnableClock(kCLOCK_Rtc);
        RTC_ClearStatusFlags(RTC, kRTC_AlarmFlag);
        /* It was requested as the CPU started, and would end the mode at once. */
        NVIC_ClearPendingIRQ(RTC_IRQn);
    } else {
        TIMES = 0;
        CLOCK_AttachClk(kFRO32K_to_OSC32K);
        RTC_Init(RTC);
        RTC->COUNT = 0;
        RTC_EnableAlarmTimerInterruptFromDPD(RTC, true);
        RTC_StartTimer(RTC);
    }
    RTC->MATCH = RTC->COUNT + 1;

    const uint32_t levels = 1u << 4 | (cause == kRESET_CAUSE_DPDRESET_WAKEUPIO && pins == 1) << 5
                            | (cause == kRESET_CAUSE_DPDRESET_RTC) << 6 | (TIMES & 3) << 7;
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 1);
    for (uint32_t pin = 4; pin < 9; pin++) {
        GPIO_PinInit(GPIO, 1, pin, &low);
    }
    GPIO_PortSet(GPIO, 1, levels);
    SDK_DelayAtLeastUs(1000, CORE_HZ);

    POWER_EnterDeepPowerDown(0, LOWPOWER_SRAMRETCTRL_RETEN_RAM10, WAKEUP_RTC_LITE_ALARM_WAKEUP,
                             LOWPOWER_WAKEUPIOSRC_RISING << LOWPOWER_WAKEUPIOSRC_PIO0_INDEX);
    while (true) {
    }
}
