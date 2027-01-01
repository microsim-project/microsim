// Goes dormant from the crystal oscillator until a rising edge on GPIO15, twice.
// Prints on UART0 what the timer counted meanwhile, in ms, and then the frequency
// of the system clock in kHz.
#include <stdio.h>
#include "hardware/clocks.h"
#include "pico/low_power.h"
#include "pico/stdlib.h"

#define WAKE_PIN 15

int main(void) {
    stdio_init_all();
    for (int i = 0; i < 2; i++) {
        printf("dormant\n");
        stdio_flush();
        uart_default_tx_wait_blocking();
        absolute_time_t start = get_absolute_time();
        int result = low_power_dormant_until_gpio_pin_state(WAKE_PIN, true, true,
                                                            DORMANT_CLOCK_SOURCE_XOSC, NULL);
        int64_t elapsed = absolute_time_diff_us(start, get_absolute_time());
        stdio_init_all();
        printf("awake: %d, %u ms, %u kHz\n", result, (uint) (elapsed / 1000),
               (uint) frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS));
    }
    while (true) tight_loop_contents();
}
