// Toggles the LED of a Raspberry Pi Pico 2 each millisecond, sleeping until an
// alarm of TIMER0 in between.
#include "pico/stdlib.h"

int main(void) {
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    while (true) {
        gpio_xor_mask(1u << PICO_DEFAULT_LED_PIN);
        sleep_ms(1);
    }
}
