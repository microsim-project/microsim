/* Deep-sleep mode, until the alarm of the RTC every second, which toggles
 * PIO1_6, or a rising edge on PIO0_1, which toggles PIO1_5. PIO1_4 is high while
 * the program is awake. */

#include <fsl_inputmux.h>
#include <fsl_pint.h>
#include <fsl_rtc.h>

#include "board.h"

static void button_pressed(pint_pin_int_t input, pint_status_t *status) {
    (void)input;
    (void)status;
    GPIO_PortToggle(GPIO, 1, 1 << 5);
}

void RTC_IRQHandler(void) {
    RTC_ClearStatusFlags(RTC, kRTC_AlarmFlag);
    RTC->MATCH = RTC->COUNT + 1;
    GPIO_PortToggle(GPIO, 1, 1 << 6);
}

static void rtc_start(void) {
    CLOCK_AttachClk(kFRO32K_to_OSC32K);
    RTC_Init(RTC);
    RTC->COUNT = 0;
    RTC->MATCH = 1;
    RTC_StartTimer(RTC);
    RTC_EnableInterrupts(RTC, kRTC_AlarmInterruptEnable);
    EnableIRQ(RTC_IRQn);
}

static void button_start(void) {
    CLOCK_EnableClock(kCLOCK_Iocon);
    CLOCK_EnableClock(kCLOCK_Gpio0);
    IOCON_PinMuxSet(IOCON, 0, 1, IOCON_FUNC0 | IOCON_DIGITAL_EN);
    INPUTMUX_Init(INPUTMUX);
    INPUTMUX_AttachSignal(INPUTMUX, kPINT_PinInt0, kINPUTMUX_GpioPort0Pin1ToPintsel);
    PINT_Init(PINT);
    PINT_SetCallback(PINT, button_pressed);
    PINT_PinInterruptConfig(PINT, kPINT_PinInt0, kPINT_PinIntEnableRiseEdge);
    PINT_EnableCallback(PINT);
}

int main(void) {
    clock_init();
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 1);
    for (uint32_t pin = 4; pin < 7; pin++) {
        GPIO_PinInit(GPIO, 1, pin, &low);
    }
    rtc_start();
    button_start();
    while (true) {
        GPIO_PinWrite(GPIO, 1, 4, 0);
        POWER_EnterDeepSleep(kPDRUNCFG_PD_FRO32K, 0,
                             WAKEUP_GPIO_INT0_0 | WAKEUP_RTC_LITE_ALARM_WAKEUP, 0);
        GPIO_PinWrite(GPIO, 1, 4, 1);
        /* The chip wakes on its 12 MHz FRO. */
        clock_init();
    }
}
