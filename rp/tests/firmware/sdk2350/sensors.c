// Measures GPIO26 and the temperature sensor with the ADC, reads a byte from a
// PCF8574 on I2C0 and shifts it into a 74HC595 on SPI0, and prints what it got
// on UART0.
#include <stdio.h>

#include "hardware/adc.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"

int main(void) {
    stdio_init_all();

    adc_init();
    adc_gpio_init(26);
    adc_select_input(0);
    printf("%u\n", adc_read());
    adc_set_temp_sensor_enabled(true);
    adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
    printf("%u\n", adc_read());

    i2c_init(i2c0, 100 * 1000);
    for (uint gpio = 4; gpio < 6; gpio++) {
        gpio_set_function(gpio, GPIO_FUNC_I2C);
        gpio_pull_up(gpio);
    }
    uint8_t port = 0;
    int count = i2c_read_blocking(i2c0, 0x20, &port, 1, false);
    printf("%d %02x\n", count, port);

    spi_init(spi0, 1000 * 1000);
    for (uint gpio = 16; gpio < 20; gpio++) gpio_set_function(gpio, GPIO_FUNC_SPI);
    spi_write_blocking(spi0, &port, 1);
    printf("done\n");
    while (true) sleep_ms(1000);
}
