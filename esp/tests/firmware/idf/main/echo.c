// Sends back in upper case what UART0 receives at 115200 baud, with the driver
// and its interrupts, on the pins TX and RX of an ESP32-C3 Super Mini.
#include <ctype.h>

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"

#define PORT UART_NUM_0

void app_main(void)
{
    const uart_config_t config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(PORT, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &config));
    uart_write_bytes(PORT, "ready\r\n", 7);
    while (true) {
        char byte;
        if (uart_read_bytes(PORT, &byte, 1, portMAX_DELAY) == 1) {
            byte = toupper((unsigned char)byte);
            uart_write_bytes(PORT, &byte, 1);
        }
    }
}
