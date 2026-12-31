/* The LED on PIO1_6 blinks from the SysTick timer, ten times in a second. Each
 * press of the button on PIO1_9, to ground, switches the LED on PIO1_4 by a pin
 * interrupt, and both buttons, with that on PIO1_18, light that on PIO1_7 by a
 * group interrupt. The LEDs are on while their pins are low. */

#include <fsl_gint.h>
#include <fsl_inputmux.h>
#include <fsl_pint.h>

#include "board.h"

#define PORT 1
#define RED 6
#define GREEN 7
#define BLUE 4
#define USER 9
#define WAKE 18

void SysTick_Handler(void) { GPIO_PortToggle(GPIO, PORT, 1 << RED); }

static void pressed(pint_pin_int_t interrupt, pint_status_t *status) {
    (void)interrupt;
    (void)status;
    GPIO_PortToggle(GPIO, PORT, 1 << BLUE);
}

static void both_pressed(void) { GPIO_PinWrite(GPIO, PORT, GREEN, 0); }

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    const uint32_t button = IOCON_FUNC0 | IOCON_MODE_PULLUP | IOCON_DIGITAL_EN;
    IOCON_PinMuxSet(IOCON, PORT, USER, button);
    IOCON_PinMuxSet(IOCON, PORT, WAKE, button);
    const gpio_pin_config_t led = {kGPIO_DigitalOutput, 1};
    GPIO_PortInit(GPIO, PORT);
    GPIO_PinInit(GPIO, PORT, RED, &led);
    GPIO_PinInit(GPIO, PORT, GREEN, &led);
    GPIO_PinInit(GPIO, PORT, BLUE, &led);

    INPUTMUX_Init(INPUTMUX);
    INPUTMUX_AttachSignal(INPUTMUX, kPINT_PinInt0, kINPUTMUX_GpioPort1Pin9ToPintsel);
    INPUTMUX_Deinit(INPUTMUX);
    PINT_Init(PINT);
    PINT_SetCallback(PINT, pressed);
    PINT_PinInterruptConfig(PINT, kPINT_PinInt0, kPINT_PinIntEnableFallEdge);
    PINT_EnableCallback(PINT);

    GINT_Init(GINT0);
    GINT_SetCtrl(GINT0, kGINT_CombineAnd, kGINT_TrigEdge, both_pressed);
    GINT_ConfigPins(GINT0, kGINT_Port1, 0, 1 << USER | 1 << WAKE);
    GINT_EnableCallback(GINT0);

    SysTick_Config(CORE_HZ / 20);
    while (true) {
        __WFI();
    }
}
