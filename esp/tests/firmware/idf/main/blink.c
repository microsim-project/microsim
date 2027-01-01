// Blinks the blue LED of an ESP32-C3 Super Mini from a task: on for 100 ms, off
// for 400 ms.
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// The LED is between the 3.3 V and GPIO8.
#define LED GPIO_NUM_8

static void blink(void *argument)
{
    while (true) {
        gpio_set_level(LED, 0);
        vTaskDelay(pdMS_TO_TICKS(100));
        gpio_set_level(LED, 1);
        vTaskDelay(pdMS_TO_TICKS(400));
    }
}

void app_main(void)
{
    gpio_set_level(LED, 1);
    const gpio_config_t led = {.pin_bit_mask = BIT64(LED), .mode = GPIO_MODE_OUTPUT};
    ESP_ERROR_CHECK(gpio_config(&led));
    xTaskCreate(blink, "blink", 2048, NULL, 5, NULL);
}
