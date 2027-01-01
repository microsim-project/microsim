// Stops the PLL that the chip runs from. The resus circuit revives the chip, and
// its callback starts the PLL again and prints the system clock on UART0, in Hz,
// before and after.
#include <stdio.h>
#include "hardware/clocks.h"
#include "hardware/pll.h"
#include "pico/stdlib.h"

static volatile bool revived;

static void on_resus(void) {
    uint before = clock_get_hz(clk_sys);
    pll_init(pll_sys, 1, 1500 * MHZ, 6, 2);
    clock_configure(clk_sys, CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
                    CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS, 125 * MHZ, 125 * MHZ);
    stdio_init_all();
    printf("%u\n%u\n", before, (uint) clock_get_hz(clk_sys));
    revived = true;
}

int main(void) {
    stdio_init_all();
    printf("stopping\n");
    uart_default_tx_wait_blocking();
    clocks_enable_resus(on_resus);
    pll_deinit(pll_sys);
    while (!revived) tight_loop_contents();
    printf("revived\n");
    while (true) tight_loop_contents();
}
