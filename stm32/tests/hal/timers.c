// TIM1's channel 1 and its complement on PA8 and PA7: PWM of 1000 cycles, high
// for a quarter, with 1 µs of dead time. TIM3's channel 1 on PB4: PWM at 1 kHz. TIM14
// captures PA4, and TIM16 counts milliseconds by interrupt. On the U545, which
// has no TIM14, TIM16 captures PA6 and TIM17 counts.
#include "bench.h"

#if defined(STM32U545xx)
#define CAPTURES TIM16
#define CAPTURES_IRQn TIM16_IRQn
#define CAPTURES_IRQHandler TIM16_IRQHandler
#define CAPTURED GPIO_PIN_6
#define CAPTURED_AF GPIO_AF14_TIM16
#define COUNTS TIM17
#define COUNTS_IRQn TIM17_IRQn
#define COUNTS_IRQHandler TIM17_IRQHandler
#else
#define CAPTURES TIM14
#define CAPTURES_IRQn TIM14_IRQn
#define CAPTURES_IRQHandler TIM14_IRQHandler
#define CAPTURED GPIO_PIN_4
#define CAPTURED_AF GPIO_AF4_TIM14
#define COUNTS TIM16
#define COUNTS_IRQn TIM16_IRQn
#define COUNTS_IRQHandler TIM16_IRQHandler
#endif

static TIM_HandleTypeDef tim1, tim3, capturing, counting;
static volatile uint32_t updates, captures, captured[2];

void CAPTURES_IRQHandler(void) {
    HAL_TIM_IRQHandler(&capturing);
}

void COUNTS_IRQHandler(void) {
    HAL_TIM_IRQHandler(&counting);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *of) {
    if (of == &counting)
        updates++;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *of) {
    if (captures < 2)
        captured[captures] = HAL_TIM_ReadCapturedValue(of, TIM_CHANNEL_1);
    captures++;
}

// `prescaler` cycles of the clock for a count, and `period` counts.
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
    TIM_OC_InitTypeDef quarter = {
        .OCMode = TIM_OCMODE_PWM1,
        .Pulse = 250,
        .OCPolarity = TIM_OCPOLARITY_HIGH,
        .OCNPolarity = TIM_OCNPOLARITY_HIGH,
        .OCIdleState = TIM_OCIDLESTATE_RESET,
        .OCNIdleState = TIM_OCNIDLESTATE_RESET,
    };
    TIM_BreakDeadTimeConfigTypeDef dead_time = {
#if MHZ < 128
        .DeadTime = MHZ,
#else
        // In steps of two cycles, from 64 of them.
        .DeadTime = 0x80 | (MHZ / 2 - 64),
#endif
        .BreakState = TIM_BREAK_DISABLE,
        .BreakPolarity = TIM_BREAKPOLARITY_HIGH,
        .LockLevel = TIM_LOCKLEVEL_OFF,
        .AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE,
    };
    TIM_IC_InitTypeDef rising = {
        .ICPolarity = TIM_ICPOLARITY_RISING,
        .ICSelection = TIM_ICSELECTION_DIRECTTI,
        .ICPrescaler = TIM_ICPSC_DIV1,
    };
    start();
    setup(GPIOA, GPIO_PIN_7 | GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM1);
    setup(GPIOB, GPIO_PIN_4, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM3);
    setup(GPIOA, CAPTURED, GPIO_MODE_AF_PP, GPIO_PULLDOWN, CAPTURED_AF);
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_TIM16_CLK_ENABLE();
#if defined(STM32U545xx)
    __HAL_RCC_TIM17_CLK_ENABLE();
#else
    __HAL_RCC_TIM14_CLK_ENABLE();
#endif

    base(&tim1, TIM1, 1, 1000);
    TRY(HAL_TIM_PWM_Init(&tim1));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim1, &quarter, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_ConfigBreakDeadTime(&tim1, &dead_time));
    TRY(HAL_TIM_PWM_Start(&tim1, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_PWMN_Start(&tim1, TIM_CHANNEL_1));

    base(&tim3, TIM3, MHZ, 1000);
    TRY(HAL_TIM_PWM_Init(&tim3));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim3, &quarter, TIM_CHANNEL_1));
    TRY(HAL_TIM_PWM_Start(&tim3, TIM_CHANNEL_1));

    base(&capturing, CAPTURES, MHZ, 0x10000);
    TRY(HAL_TIM_IC_Init(&capturing));
    TRY(HAL_TIM_IC_ConfigChannel(&capturing, &rising, TIM_CHANNEL_1));
    HAL_NVIC_EnableIRQ(CAPTURES_IRQn);
    TRY(HAL_TIM_IC_Start_IT(&capturing, TIM_CHANNEL_1));

    base(&counting, COUNTS, MHZ, 1000);
    TRY(HAL_TIM_Base_Init(&counting));
    HAL_NVIC_EnableIRQ(COUNTS_IRQn);
    TRY(HAL_TIM_Base_Start_IT(&counting));

    say("ready\n");
    updates = captures = 0;
    HAL_Delay(9); // It waits for a tick more.
    report("updates", updates);
    EXPECT(captures >= 2);
    report("period", (captured[1] - captured[0]) & 0xFFFF);
    for (;;)
        ;
}
