// Has the watchdog reset the chip in three ways with the Pico SDK, and prints on
// UART0 what each boot finds: a watchdog that is not updated in time, a reboot
// to code in the SRAM, and a trigger from there.
#include <stdint.h>
#include <stdio.h>
#include "hardware/structs/psm.h"
#include "hardware/watchdog.h"
#include "pico/stdlib.h"

#define FROM_SRAM 0x600DF00Du

// The boot ROM starts this. The flash is not set up yet.
static void __no_inline_not_in_flash_func(from_sram)(void) {
    watchdog_hw->scratch[1] = FROM_SRAM;
    psm_hw->wdsel = PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS);
    watchdog_hw->ctrl = WATCHDOG_CTRL_TRIGGER_BITS;
    while (true) tight_loop_contents();
}

int main(void) {
    stdio_init_all();
    if (!watchdog_caused_reboot()) {
        printf("clean\n");
        watchdog_enable(5, true);
        for (int i = 0; i < 4; i++) {
            sleep_ms(3);
            watchdog_update();
        }
        printf("updated\n");
    } else if (watchdog_enable_caused_reboot()) {
        printf("too late, reason %lu\n", (unsigned long)watchdog_hw->reason);
        stdio_flush();
        watchdog_reboot((uint32_t)(uintptr_t)from_sram, SRAM_END, 1);
    } else if (watchdog_hw->scratch[1] == FROM_SRAM) {
        printf("from the SRAM, reason %lu\n", (unsigned long)watchdog_hw->reason);
    }
    while (true) tight_loop_contents();
}
