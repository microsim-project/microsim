// Measures each of the chip's clocks with the frequency counter and prints them
// on UART0, in kHz. The clock inputs are not connected.
#include <stdio.h>
#include "hardware/clocks.h"
#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();
    for (uint src = 0; src <= CLOCKS_FC0_SRC_VALUE_CLK_RTC; src++) {
        if (src == CLOCKS_FC0_SRC_VALUE_CLKSRC_GPIN0) continue;
        if (src == CLOCKS_FC0_SRC_VALUE_CLKSRC_GPIN1) continue;
        printf("%u\n", (uint) frequency_count_khz(src));
    }
    while (true) sleep_ms(1000);
}
