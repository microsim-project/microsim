/* CTIMER0 has a PWM signal of 20 kHz on CT0MAT0, PIO0_0, high for a quarter of
 * its period. CTIMER2 captures both edges of the signal on CT_INP0, PIO0_1, in
 * microseconds, and the program answers a pulse with one of twice its length on
 * PIO1_6, which the MRT times. */

#include <fsl_ctimer.h>
#include <fsl_inputmux.h>
#include <fsl_mrt.h>

#include "board.h"

#define CAPTURE kCTIMER_Capture_0

static volatile uint32_t rise;

static void pwm_start(void) {
    CLOCK_AttachClk(kFRO_HF_to_CTIMER0);
    ctimer_config_t config;
    CTIMER_GetDefaultConfig(&config);
    CTIMER_Init(CTIMER0, &config);
    CTIMER_SetupPwm(CTIMER0, kCTIMER_Match_3, kCTIMER_Match_0, 25, 20000, CORE_HZ, false);
    CTIMER_StartTimer(CTIMER0);
}

static void captured(uint32_t flags) {
    (void)flags;
    const uint32_t count = CTIMER_GetCaptureValue(CTIMER2, CAPTURE);
    if (GPIO_PinRead(GPIO, 0, 1)) {
        rise = count;
        return;
    }
    GPIO_PinWrite(GPIO, 1, 6, 1);
    MRT_StartTimer(MRT0, kMRT_Channel_0, USEC_TO_COUNT(2 * (count - rise), CORE_HZ));
}

void MRT0_IRQHandler(void) {
    MRT_ClearStatusFlags(MRT0, kMRT_Channel_0, kMRT_TimerInterruptFlag);
    GPIO_PinWrite(GPIO, 1, 6, 0);
}

static ctimer_callback_t callbacks[8] = {0, 0, 0, 0, captured};

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 0, IOCON_FUNC3 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 1, IOCON_FUNC3 | IOCON_DIGITAL_EN);
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 0);
    GPIO_PortInit(GPIO, 1);
    GPIO_PinInit(GPIO, 1, 6, &low);
    INPUTMUX_Init(INPUTMUX);
    INPUTMUX_AttachSignal(INPUTMUX, CAPTURE, kINPUTMUX_CtimerInp0ToTimer2Captsel);
    pwm_start();

    mrt_config_t mrt;
    MRT_GetDefaultConfig(&mrt);
    MRT_Init(MRT0, &mrt);
    MRT_SetupChannelMode(MRT0, kMRT_Channel_0, kMRT_OneShotMode);
    MRT_EnableInterrupts(MRT0, kMRT_Channel_0, kMRT_TimerInterruptEnable);
    EnableIRQ(MRT0_IRQn);

    CLOCK_AttachClk(kFRO_HF_to_CTIMER2);
    ctimer_config_t config;
    CTIMER_GetDefaultConfig(&config);
    config.prescale = CORE_HZ / 1000000 - 1;
    CTIMER_Init(CTIMER2, &config);
    CTIMER_RegisterCallBack(CTIMER2, callbacks, kCTIMER_MultipleCallback);
    CTIMER_SetupCapture(CTIMER2, CAPTURE, kCTIMER_Capture_BothEdge, true);
    CTIMER_StartTimer(CTIMER2);
    while (true) {
        __WFI();
    }
}
