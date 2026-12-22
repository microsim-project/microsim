// Four digits on the LED controller: PA15 and PB3 to PB5 are the common lines,
// PB8 is segment A and PA0, PA1, PA4, PA5 and PA6 are B, C, F, G and the point.
// The console has the pins of D and E.
#include "bench.h"

int main(void) {
    LED_HandleTypeDef led = {
        .Instance = LED,
        .Init = {
            .ComDrive = LED_COMDRIVE_HIGH,
            .Prescaler = 48 - 1,
            .ComNum = 4 - 1,
            .LightTime = 200,
            .DeadTime = 10,
        },
    };
    start();
    __HAL_RCC_LED_CLK_ENABLE();
    setup(GPIOA, GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF6_LED);
    setup(GPIOB, GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF6_LED);
    setup(GPIOB, GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF3_LED);
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_AF_PP,
          GPIO_NOPULL, GPIO_AF3_LED);
    TRY(HAL_LED_Init(&led));
    TRY(HAL_LED_SetComDisplay(&led, LED_COM0, LED_DISP_1));
    TRY(HAL_LED_SetComDisplay(&led, LED_COM1, LED_DISP_7));
    TRY(HAL_LED_SetComDisplay(&led, LED_COM2, LED_DISP_8));
    TRY(HAL_LED_SetComDisplay(&led, LED_COM3, LED_DISP_NONE));
    say("ready\n");
    for (;;)
        ;
}
