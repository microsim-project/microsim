/* STM8S103F3 firmware blinking an LED on PB5, which pulls it low to light
 * it, from a busy loop at fMASTER = 16 MHz, or with RESET_CLOCK at the
 * 2 MHz of reset. */

#include <stdint.h>

#define CLK_CKDIVR (*(volatile uint8_t *)0x50C6)
#define PB_ODR (*(volatile uint8_t *)0x5005)
#define PB_DDR (*(volatile uint8_t *)0x5007)

#define LED (1 << 5)

/* About 100 ms at 16 MHz, 800 ms at 2 MHz. */
static void delay(void)
{
    for (volatile uint16_t outer = 0; outer < 100; outer++) {
        for (volatile uint16_t inner = 0; inner < 1331; inner++) {
        }
    }
}

void main(void)
{
#ifndef RESET_CLOCK
    /* HSIDIV = 1, from HSI/8 after reset. */
    CLK_CKDIVR = 0x00;
#endif
    /* PB5 is true open drain: an output pulls low for 0 and lets go for
     * 1. */
    PB_DDR |= LED;
    for (;;) {
        delay();
        PB_ODR ^= LED;
    }
}
