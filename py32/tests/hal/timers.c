// TIM1's channel 1 and its complement on PA8 and PA7: PWM of 1000 cycles, high for
// a quarter, with 1 µs of dead time. TIM3's channel 1 on PB4: PWM at 1 kHz. TIM14
// captures PA4, and TIM16 counts milliseconds by interrupt. The PY32F031 has TIM2
// for TIM3, whose 32 bits count the cycles without a prescaler.
#include "bench.h"

#ifdef PY32F031x8
#define MHZ 72
#define SLOW TIM2
#define SLOW_AF GPIO_AF1_TIM2
#define SLOW_PRESCALER 1
#define __HAL_RCC_SLOW_CLK_ENABLE __HAL_RCC_TIM2_CLK_ENABLE
#else
#ifdef PY32F032x8
#define MHZ 72
#else
#define MHZ 48
#endif
#define SLOW TIM3
#define SLOW_AF GPIO_AF1_TIM3
#define SLOW_PRESCALER MHZ
#define __HAL_RCC_SLOW_CLK_ENABLE __HAL_RCC_TIM3_CLK_ENABLE
#endif
#define SLOW_PERIOD (1000 * MHZ / SLOW_PRESCALER)

static TIM_HandleTypeDef tim1, slow, tim14, tim16;
static volatile uint32_t updates, captures, captured[2];

void TIM14_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim14);
}

void TIM16_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim16);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *of) {
    if (of == &tim16)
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
        .DeadTime = MHZ,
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
    setup(GPIOB, GPIO_PIN_4, GPIO_MODE_AF_PP, GPIO_NOPULL, SLOW_AF);
    setup(GPIOA, GPIO_PIN_4, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF4_TIM14);
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_SLOW_CLK_ENABLE();
    __HAL_RCC_TIM14_CLK_ENABLE();
    __HAL_RCC_TIM16_CLK_ENABLE();

    base(&tim1, TIM1, 1, 1000);
    TRY(HAL_TIM_PWM_Init(&tim1));
    TRY(HAL_TIM_PWM_ConfigChannel(&tim1, &quarter, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_ConfigBreakDeadTime(&tim1, &dead_time));
    TRY(HAL_TIM_PWM_Start(&tim1, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_PWMN_Start(&tim1, TIM_CHANNEL_1));

    base(&slow, SLOW, SLOW_PRESCALER, SLOW_PERIOD);
    quarter.Pulse = SLOW_PERIOD / 4;
    TRY(HAL_TIM_PWM_Init(&slow));
    TRY(HAL_TIM_PWM_ConfigChannel(&slow, &quarter, TIM_CHANNEL_1));
    TRY(HAL_TIM_PWM_Start(&slow, TIM_CHANNEL_1));

    base(&tim14, TIM14, MHZ, 0x10000);
    TRY(HAL_TIM_IC_Init(&tim14));
    TRY(HAL_TIM_IC_ConfigChannel(&tim14, &rising, TIM_CHANNEL_1));
    HAL_NVIC_EnableIRQ(TIM14_IRQn);
    TRY(HAL_TIM_IC_Start_IT(&tim14, TIM_CHANNEL_1));

    base(&tim16, TIM16, MHZ, 1000);
    TRY(HAL_TIM_Base_Init(&tim16));
    HAL_NVIC_EnableIRQ(TIM16_IRQn);
    TRY(HAL_TIM_Base_Start_IT(&tim16));

    say("ready\n");
    updates = captures = 0;
    HAL_Delay(9); // It waits for a tick more.
    report("updates", updates);
    EXPECT(captures >= 2);
    report("period", (captured[1] - captured[0]) & 0xFFFF);
    for (;;)
        ;
}
