/* The SCTimer has a PWM signal of 1 kHz on SCT0_OUT0, PIO0_2, and captures both
 * edges of a pulse on SCT_GPI0, PIO0_0. The signal then is high for as long as
 * the pulse was, in hundredths of its period. */

#include <fsl_inputmux.h>
#include <fsl_sctimer.h>

#include "board.h"

#define PERIOD (CORE_HZ / 1000)

static uint32_t period_event, rise, fall;

static void fallen(void) {
    const uint32_t from = SCTIMER_GetCaptureValue(SCT0, kSCTIMER_Counter_U, rise);
    const uint32_t to = SCTIMER_GetCaptureValue(SCT0, kSCTIMER_Counter_U, fall);
    const uint32_t length = (to + PERIOD - from) % PERIOD;
    const uint32_t percent = (length + PERIOD / 200) / (PERIOD / 100);
    SCTIMER_UpdatePwmDutycycle(SCT0, kSCTIMER_Out_0, percent, period_event);
}

/* Capture the counter at an edge of the input, as `mode` says, and return the
 * number of its event. */
static uint32_t edge_capture(sctimer_event_t mode, uint32_t *captured) {
    uint32_t event;
    SCTIMER_CreateAndScheduleEvent(SCT0, mode, 0, kSCTIMER_Input_0, kSCTIMER_Counter_U, &event);
    SCTIMER_SetupCaptureAction(SCT0, kSCTIMER_Counter_U, captured, event);
    return event;
}

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 0, IOCON_FUNC4 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 2, IOCON_FUNC3 | IOCON_DIGITAL_EN);
    INPUTMUX_Init(INPUTMUX);
    INPUTMUX_AttachSignal(INPUTMUX, 0, kINPUTMUX_SctGpi0ToSct0);

    sctimer_config_t config;
    SCTIMER_GetDefaultConfig(&config);
    SCTIMER_Init(SCT0, &config);
    const sctimer_pwm_signal_param_t pwm = {kSCTIMER_Out_0, kSCTIMER_HighTrue, 25};
    SCTIMER_SetupPwm(SCT0, &pwm, kSCTIMER_EdgeAlignedPwm, 1000, CORE_HZ, &period_event);

    edge_capture(kSCTIMER_InputRiseEvent, &rise);
    const uint32_t event = edge_capture(kSCTIMER_InputFallEvent, &fall);
    SCTIMER_SetCallback(SCT0, fallen, event);
    SCTIMER_EnableInterrupts(SCT0, 1 << event);
    EnableIRQ(SCT0_IRQn);
    SCTIMER_StartTimer(SCT0, kSCTIMER_Counter_U);
    while (true) {
        __WFI();
    }
}
