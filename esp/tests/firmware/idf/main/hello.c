// Greets over the USB Serial/JTAG of an ESP32-C3 ten times a second, and counts.
#include <stdio.h>

#include "esp_chip_info.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

void app_main(void)
{
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    for (int count = 1;; count++) {
        printf("Hello from revision %d.%d, %d\n", chip.revision / 100, chip.revision % 100, count);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}
