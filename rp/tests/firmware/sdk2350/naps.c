// Saves power with the Pico SDK, and prints on UART0. It sleeps until TIMER0's
// alarm, goes dormant until the always-on timer's, and then has the power manager
// switch the cores off, first until that alarm and then until GPIO2 rises. Each
// time it starts from the boot ROM again, with its persistent data kept.
#include <stdio.h>

#include "hardware/rosc.h"
#include "hardware/structs/powman.h"
#include "hardware/sync.h"
#include "pico/low_power.h"
#include "pico/stdlib.h"

#define BUTTON 2

static uint __persistent_data(starts);
static uint __persistent_data(resumes);
static uint64_t __persistent_data(off_since);

static void resumed(__unused pstate_bitset_t *pstate) {
    resumes++;
}

static uint64_t now(void) {
    return to_ms_64_since_boot(aon_timer_get_absolute_time());
}

int main(void) {
    stdio_init_all();
    starts++;
    printf("start %u, resumed %u, by %lx\n", starts, resumes,
           (unsigned long)powman_hw->last_swcore_pwrup);
    if (starts == 1) {
        uint64_t from = time_us_64();
        low_power_sleep_for_ms(5, NULL, true);
        printf("slept %lu ms\n", (unsigned long)((time_us_64() - from) / 1000));

        low_power_start_aon_timer();
        // The timer takes the crystal at its next tick, and until then no other.
        sleep_ms(2);
        // The boot ROM leaves the ring oscillator divided by 2 from revision A3
        // on, and the SDK runs clk_ref from it undivided as it wakes: 44 MHz,
        // where 25 MHz is the limit. Divided by 8, as after reset, it is 11 MHz.
        rosc_write(&rosc_hw->div, ROSC_DIV_VALUE_PASS + 8);
        uint64_t since = now();
        int failed = low_power_dormant_for_ms(30, DORMANT_CLOCK_SOURCE_LPOSC, NULL);
        printf("dormant for %lu ms, %d\n", (unsigned long)(now() - since), failed);

        off_since = now();
        stdio_flush();
        failed = low_power_pstate_for_ms(20, NULL, resumed);
        printf("failed: %d\n", failed);
    } else if (starts == 2) {
        printf("off for %d\n", now() - off_since >= 20 && now() - off_since < 40);
        stdio_flush();
        gpio_init(BUTTON);
        gpio_pull_down(BUTTON);
        int failed = low_power_pstate_until_gpio_pin_state(BUTTON, true, true, NULL, resumed);
        printf("failed: %d\n", failed);
    }
    printf("done\n");
    while (true) __wfi();
}
