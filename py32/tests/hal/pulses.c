// The PY32L090's timers at 72 MHz. TIM1's channel 1 and its complement on PC12 and
// PC10: PWM of 1000 cycles, high for a quarter, with 1 us of dead time. The PWM
// timer's on PC1 and PC2: 1440 cycles, 360 of them high, and no dead time. TIM3's
// channel 1 on PD2: PWM at 1 kHz. LPTIM2 on PC8: 1024 Hz from the LSI, half of it
// high. TIM15 captures PA6, and TIM7 counts milliseconds by interrupt.
#include "bench.h"

#define MHZ 72

static TIM_HandleTypeDef tim1, tim3, tim7, tim15;
static PWM_HandleTypeDef pwm;
static LPTIM_HandleTypeDef lptim;
static volatile uint32_t updates, captures, captured[2];

void TIM7_LPTIM2_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim7);
}

void TIM15_IRQHandler(void) {
    HAL_TIM_IRQHandler(&tim15);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *of) {
    if (of == &tim7)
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

static void waves(void) {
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
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();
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
}

static void pwm_timer(void) {
    PWM_OC_InitTypeDef quarter = {
        .OCMode = PWM_OCMODE_PWM1,
        .Pulse = 360,
        .OCPolarity = PWM_OCPOLARITY_HIGH,
        .OCNPolarity = PWM_OCNPOLARITY_HIGH,
    };
    __HAL_RCC_PWM_CLK_ENABLE();
    pwm.Instance = PWM;
    pwm.Init.Prescaler = 0;
    pwm.Init.CounterMode = PWM_COUNTERMODE_UP;
    pwm.Init.Period = 1440 - 1;
    pwm.Init.ClockDivision = PWM_CLOCKDIVISION_DIV1;
    pwm.Init.AutoReloadPreload = PWM_AUTORELOAD_PRELOAD_ENABLE;
    TRY(HAL_PWM_PWM_Init(&pwm));
    TRY(HAL_PWM_PWM_ConfigChannel(&pwm, &quarter, PWM_CHANNEL_1));
    TRY(HAL_PWM_PWM_Start(&pwm, PWM_CHANNEL_1));
    TRY(HAL_PWMEx_PWMN_Start(&pwm, PWM_CHANNEL_1));
}

static void slow_wave(void) {
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_LPTIM2,
        .Lptim2ClockSelection = RCC_LPTIM2CLKSOURCE_LSI,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    __HAL_RCC_LPTIM2_CLK_ENABLE();
    lptim.Instance = LPTIM2;
    lptim.Init.Clock.Source = LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC;
    lptim.Init.Clock.Prescaler = LPTIM_PRESCALER_DIV1;
    lptim.Init.Trigger.Source = LPTIM_TRIGSOURCE_SOFTWARE;
    lptim.Init.OutputPolarity = LPTIM_OUTPUTPOLARITY_HIGH;
    lptim.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    TRY(HAL_LPTIM_Init(&lptim));
    TRY(HAL_LPTIM_PWM_Start(&lptim, 32 - 1, 16 - 1));
}

int main(void) {
    TIM_IC_InitTypeDef rising = {
        .ICPolarity = TIM_ICPOLARITY_RISING,
        .ICSelection = TIM_ICSELECTION_DIRECTTI,
        .ICPrescaler = TIM_ICPSC_DIV1,
    };
    start();
    setup(GPIOC, GPIO_PIN_10 | GPIO_PIN_12, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_TIM1);
    setup(GPIOC, GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_PWM);
    setup(GPIOC, GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF0_PWM);
    setup(GPIOC, GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_LPTIM2);
    setup(GPIOD, GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF1_TIM3);
    setup(GPIOA, GPIO_PIN_6, GPIO_MODE_AF_PP, GPIO_PULLDOWN, GPIO_AF8_TIM15);
    waves();
    pwm_timer();
    slow_wave();

    __HAL_RCC_TIM15_CLK_ENABLE();
    base(&tim15, TIM15, MHZ, 0x10000);
    TRY(HAL_TIM_IC_Init(&tim15));
    TRY(HAL_TIM_IC_ConfigChannel(&tim15, &rising, TIM_CHANNEL_1));
    HAL_NVIC_EnableIRQ(TIM15_IRQn);
    TRY(HAL_TIM_IC_Start_IT(&tim15, TIM_CHANNEL_1));

    __HAL_RCC_TIM7_CLK_ENABLE();
    base(&tim7, TIM7, MHZ, 1000);
    TRY(HAL_TIM_Base_Init(&tim7));
    HAL_NVIC_EnableIRQ(TIM7_LPTIM2_IRQn);
    TRY(HAL_TIM_Base_Start_IT(&tim7));

    say("ready\n");
    updates = captures = 0;
    HAL_Delay(9); // It waits for a tick more.
    report("updates", updates);
    EXPECT(captures >= 2);
    report("period", (captured[1] - captured[0]) & 0xFFFF);
    for (;;)
        ;
}
