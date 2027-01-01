/* The program of CPU1. It answers each number that comes through the mailbox with
 * its square, and toggles PIO1_6 every millisecond by its own SysTick. */

#include <fsl_gpio.h>
#include <fsl_mailbox.h>

#define CORE_HZ 96000000

void MAILBOX_IRQHandler(void) {
    const uint32_t number = MAILBOX_GetValue(MAILBOX, kMAILBOX_CM33_Core1);
    MAILBOX_ClearValueBits(MAILBOX, kMAILBOX_CM33_Core1, number);
    MAILBOX_SetValue(MAILBOX, kMAILBOX_CM33_Core0, number * number);
}

void SysTick_Handler(void) { GPIO_PortToggle(GPIO, 1, 1 << 6); }

int main(void) {
    EnableIRQ(MAILBOX_IRQn);
    SysTick_Config(CORE_HZ / 1000);
    while (true) {
        __WFI();
    }
}
