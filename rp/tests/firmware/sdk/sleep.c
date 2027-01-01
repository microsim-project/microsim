// Sleeps for 20 ms, which the timer ends, and then until an alarm of the RTC two
// to three seconds away, with the timer's clock gated. Prints on UART0 how long
// each took by the timer, in ms.
#include <stdio.h>
#include "pico/low_power.h"
#include "pico/stdlib.h"

static uint32_t elapsed_ms(absolute_time_t since) {
    return (uint32_t) (absolute_time_diff_us(since, get_absolute_time()) / 1000);
}

int main(void) {
    stdio_init_all();
    absolute_time_t start = get_absolute_time();
    int result = low_power_sleep_for_ms(20, NULL, true);
    printf("timer: %d, %u ms\n", result, (uint) elapsed_ms(start));

    low_power_start_aon_timer();
    start = get_absolute_time();
    result = low_power_sleep_until_aon_timer(aon_timer_make_timeout_time_ms(3000), NULL, true);
    printf("RTC: %d, %u ms\n", result, (uint) elapsed_ms(start));
    while (true) tight_loop_contents();
}
