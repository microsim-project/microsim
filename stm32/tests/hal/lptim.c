// LPTIM1's PWM on PB2: 1000 cycles of PCLK, high for 750 of them. LPTIM2 counts
// milliseconds by interrupt, at PCLK divided by 64.
#include "bench.h"

static LPTIM_HandleTypeDef lptim1, lptim2;
static volatile uint32_t matches;

void TIM7_LPTIM2_IRQHandler(void) {
    HAL_LPTIM_IRQHandler(&lptim2);
}

void HAL_LPTIM_AutoReloadMatchCallback(LPTIM_HandleTypeDef *of) {
    if (of == &lptim2)
        matches++;
}

static void init(LPTIM_HandleTypeDef *lptim, LPTIM_TypeDef *instance, uint32_t prescaler) {
    lptim->Instance = instance;
    lptim->Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
    lptim->Init.Clock.Prescaler = prescaler;
    lptim->Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
    lptim->Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
    lptim->Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    lptim->Init.CounterSource = LPTIM_COUNTERSOURCE_INTERNAL;
    lptim->Init.Input1Source = LPTIM_INPUT1SOURCE_GPIO;
    lptim->Init.Input2Source = LPTIM_INPUT2SOURCE_GPIO;
    TRY(HAL_LPTIM_Init(lptim));
}

int main(void) {
    start();
    setup(GPIOB, GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF5_LPTIM1);
    __HAL_RCC_LPTIM1_CLK_ENABLE();
    __HAL_RCC_LPTIM2_CLK_ENABLE();
    init(&lptim1, LPTIM1, LPTIM_PRESCALER_DIV1);
    TRY(HAL_LPTIM_PWM_Start(&lptim1, 999, 249));

    init(&lptim2, LPTIM2, LPTIM_PRESCALER_DIV64);
    HAL_NVIC_EnableIRQ(TIM7_LPTIM2_IRQn);
    TRY(HAL_LPTIM_Counter_Start_IT(&lptim2, MHZ * 1000 / 64 - 1));

    say("ready\n");
    matches = 0;
    HAL_Delay(9); // It waits for a tick more.
    report("matches", matches);
    for (;;)
        ;
}
