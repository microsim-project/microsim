// PA5 toggles with HAL_Delay, and PA6 at each edge on PB3 and PA12, by EXTI.
// PA12 has its line in the fourth EXTICR.
#include "bench.h"

static volatile uint32_t edges;

void EXTI2_3_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_3);
}

void EXTI4_15_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_12);
}

void HAL_GPIO_EXTI_Rising_Callback(uint16_t pin) {
    (void)pin;
    edges += 1;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
}

void HAL_GPIO_EXTI_Falling_Callback(uint16_t pin) {
    (void)pin;
    edges += 10;
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_6);
}

int main(void) {
    start();
    setup(GPIOA, GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    setup(GPIOA, GPIO_PIN_12, GPIO_MODE_IT_RISING_FALLING, GPIO_PULLUP, 0);
    setup(GPIOB, GPIO_PIN_3, GPIO_MODE_IT_RISING_FALLING, GPIO_PULLUP, 0);
    HAL_NVIC_SetPriority(EXTI2_3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI2_3_IRQn);
    HAL_NVIC_SetPriority(EXTI4_15_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);
    say("ready\n");
    for (int i = 0; i < 10; i++) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        HAL_Delay(2);
    }
    report("edges", edges);
    EXPECT(HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_12) == GPIO_PIN_SET);
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_12);
    say("done\n");
    TRY(HAL_DeInit());
    for (;;)
        ;
}
