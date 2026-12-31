// Toggles the LED of a Raspberry Pi Pico 2 each millisecond, by counting the
// cycles of clk_sys, which the Pico SDK has set up for 150 MHz.
#include "hardware/clocks.h"
#include "hardware/gpio.h"

int main(void) {
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    while (true) {
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        busy_wait_at_least_cycles(clock_get_hz(clk_sys) / 1000);
    }
}
