// Measures with the ADC and prints the results on UART0: GPIO26, GPIO27 and the
// temperature sensor with a conversion each, and then the two pins in turn with
// the DMA, as 8 bits.
#include <stdint.h>
#include <stdio.h>
#include "hardware/adc.h"
#include "hardware/dma.h"
#include "pico/stdlib.h"

static uint8_t samples[8];

int main(void) {
    stdio_init_all();
    adc_init();
    adc_gpio_init(26);
    adc_gpio_init(27);
    adc_set_temp_sensor_enabled(true);
    static const uint inputs[] = {0, 1, 4};
    for (int i = 0; i < 3; i++) {
        adc_select_input(inputs[i]);
        printf("%u\n", adc_read());
    }

    adc_select_input(0);
    adc_set_round_robin(1 << 0 | 1 << 1);
    adc_fifo_setup(true, true, 1, false, true);
    adc_set_clkdiv(480 - 1);
    int channel = dma_claim_unused_channel(true);
    dma_channel_config config = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&config, DMA_SIZE_8);
    channel_config_set_read_increment(&config, false);
    channel_config_set_write_increment(&config, true);
    channel_config_set_dreq(&config, DREQ_ADC);
    dma_channel_configure(channel, &config, samples, &adc_hw->fifo, count_of(samples), true);
    adc_run(true);
    dma_channel_wait_for_finish_blocking(channel);
    adc_run(false);
    adc_fifo_drain();
    for (int i = 0; i < count_of(samples); i++) printf("%u\n", samples[i]);
    while (true) sleep_ms(1000);
}
