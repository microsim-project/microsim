// The timers at 72 MHz. TIM1's channel 1 and its complement on PA8 and PB13:
// PWM at 48 kHz, high for a quarter, with 1 µs of dead time. TIM2's channel 2
// on PA1: PWM at 1 kHz. TIM2 starts TIM3, whose channel 3 on PB0 makes 2 kHz,
// and that starts TIM15, whose channel 1 on PB14 makes 4 kHz. TIM6 and TIM7 count milliseconds and halves of them by
// interrupt.
#include "bench.h"

static TIM_HandleTypeDef tim1, tim2, tim3, tim6, tim7, tim15;
static volatile uint32_t updates[2];

void TIM6_LPTIM1_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim6);
}

void TIM7_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim7);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *of) {
    updates[of == &tim7]++;
}

// `prescaler` cycles of 72 MHz for a count, and `period` counts.
static void base(TIM_HandleTypeDef *timer, TIM_TypeDef *instance, uint32_t prescaler,
                 uint32_t period) {
    timer->Instance = instance;
    timer->Init.Prescaler = prescaler - 1;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = period - 1;
    timer->Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
}

int main(void) {
    TIM_OC_InitTypeDef pwm = {
        .OCMode = TIM_OCMODE_PWM1,
        .OCPolarity = TIM_OCPOLARITY_HIGH,
        .OCNPolarity = TIM_OCNPOLARITY_HIGH,
        .OCIdleState = TIM_OCIDLESTATE_RESET,
        .OCNIdleState = TIM_OCNIDLESTATE_RESET,
    };
    TIM_BreakDeadTimeConfigTypeDef dead_time = {
        .DeadTime = 72,
        .BreakState = TIM_BREAK_DISABLE,
        .BreakPolarity = TIM_BREAKPOLARITY_HIGH,
        .LockLevel = TIM_LOCKLEVEL_OFF,
        .AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE,
    };
    TIM_MasterConfigTypeDef update = {.MasterOutputTrigger = TIM_TRGO_UPDATE};
    TIM_SlaveConfigTypeDef tim2s = {
        .SlaveMode = TIM_SLAVEMODE_TRIGGER,
        .InputTrigger = TIM_TS_ITR1,
    };
    TIM_SlaveConfigTypeDef tim3s = {
        .SlaveMode = TIM_SLAVEMODE_TRIGGER,
        .InputTrigger = TIM15_TRIGGER,
    };
    start();
    setup(GPIOA, GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM1);
    setup(GPIOB, GPIO_PIN_13, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM1);
    setup(GPIOA, GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM2);
    setup(GPIOB, GPIO_PIN_0, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM3);
    setup(GPIOB, GPIO_PIN_14, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM15);
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM6_CLK_ENABLE();
    __HAL_RCC_TIM7_CLK_ENABLE();
    __HAL_RCC_TIM15_CLK_ENABLE();

    base(&tim1, TIM1, 1, 1500);
    pwm.Pulse = 375;
    TRY(HAL_TIM_PWM_Init(&tim1));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim1, &pwm, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_ConfigBreakDeadTime(&tim1, &dead_time));
    TRY(HAL_TIM_PWM_Start(&tim1, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_PWMN_Start(&tim1, TIM_CHANNEL_1));

    base(&tim2, TIM2, 72, 1000);
    pwm.Pulse = 250;
    TRY(HAL_TIM_PWM_Init(&tim2));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim2, &pwm, TIM_CHANNEL_2));
    TRY(HAL_TIMEx_MasterConfigSynchronization(&tim2, &update));

    base(&tim3, TIM3, 72, 500);
    pwm.Pulse = 100;
    TRY(HAL_TIM_PWM_Init(&tim3));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim3, &pwm, TIM_CHANNEL_3));
    TRY(HAL_TIMEx_MasterConfigSynchronization(&tim3, &update));

    base(&tim15, TIM15, 72, 250);
    pwm.Pulse = 50;
    TRY(HAL_TIM_PWM_Init(&tim15));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim15, &pwm, TIM_CHANNEL_1));

    // After the updates of the HAL's own, which would start them.
    TRY(HAL_TIM_SlaveConfigSynchro(&tim3, &tim2s));
    TRY(HAL_TIM_SlaveConfigSynchro(&tim15, &tim3s));
    TRY(HAL_TIM_PWM_Start(&tim3, TIM_CHANNEL_3));
    TRY(HAL_TIM_PWM_Start(&tim15, TIM_CHANNEL_1));
    EXPECT(!((TIM3->CR1 | TIM15->CR1) & TIM_CR1_CEN));
    TRY(HAL_TIM_PWM_Start(&tim2, TIM_CHANNEL_2));

    base(&tim6, TIM6, 72, 1000);
    base(&tim7, TIM7, 72, 500);
    TRY(HAL_TIM_Base_Init(&tim6));
    TRY(HAL_TIM_Base_Init(&tim7));
    HAL_NVIC_EnableIRQ(TIM6_LPTIM1_IRQn);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
    TRY(HAL_TIM_Base_Start_IT(&tim6));
    TRY(HAL_TIM_Base_Start_IT(&tim7));

    say("ready\n");
    updates[0] = updates[1] = 0;
    HAL_Delay(9); // It waits for a tick more.
    report("tim6", updates[0]);
    report("tim7", updates[1]);
    for (;;)
        ;
}
