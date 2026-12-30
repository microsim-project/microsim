// The PY32F032's TIM1 and TIM17 at the PLL's 144 MHz, twice the core's 72 MHz.
// TIM1's channel 1 and its complement on PA8 and PA7: PWM of 1440 cycles, high
// for a quarter, with 1 µs of dead time. TIM17's channel 1 on PB8: PWM of 288
// cycles, high for 36.
#include "bench.h"

static void source(uint32_t source, uint32_t latency) {
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK,
        .SYSCLKSource = source,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
    };
    TRY(HAL_RCC_ClockConfig(&clock, latency));
}

static void pwm(TIM_HandleTypeDef *timer, TIM_TypeDef *instance, uint32_t period, uint32_t width) {
    TIM_OC_InitTypeDef output = {
        .OCMode = TIM_OCMODE_PWM1,
        .Pulse = width,
        .OCPolarity = TIM_OCPOLARITY_HIGH,
        .OCNPolarity = TIM_OCNPOLARITY_HIGH,
        .OCIdleState = TIM_OCIDLESTATE_RESET,
        .OCNIdleState = TIM_OCNIDLESTATE_RESET,
    };
    timer->Instance = instance;
    timer->Init.CounterMode = TIM_COUNTERMODE_UP;
    timer->Init.Period = period - 1;
    timer->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    TRY(HAL_TIM_PWM_Init(timer));
    TRY(HAL_TIM_PWM_ConfigChannel(timer, &output, TIM_CHANNEL_1));
}

int main(void) {
    static TIM_HandleTypeDef tim1, tim17;
    start();
    source(RCC_SYSCLKSOURCE_HSISYS, FLASH_LATENCY_2);
    RCC_OscInitTypeDef pll = {
        .OscillatorType = RCC_OSCILLATORTYPE_NONE,
        .PLL = {
            .PLLState = RCC_PLL_ON,
            .PLLSource = RCC_PLLSOURCE_HSI,
            .PLLMUL = RCC_PLL_MUL18,
            .PLLDiv = RCC_PLL_DIV2,
        },
    };
    TRY(HAL_RCC_OscConfig(&pll));
    source(RCC_SYSCLKSOURCE_PLLCLK, FLASH_LATENCY_2);
    EXPECT(HAL_RCC_GetSysClockFreq() == 72000000);
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_TIM1 | RCC_PERIPHCLK_TIM17,
        .Tim1ClockSelection = RCC_TIM1CLKSOURCE_PLL,
        .Tim17ClockSelection = RCC_TIM17CLKSOURCE_PLL,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));

    setup(GPIOA, GPIO_PIN_7 | GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF2_TIM1);
    setup(GPIOB, GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF13_TIM17);
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_TIM17_CLK_ENABLE();
    pwm(&tim1, TIM1, 1440, 360);
    TIM_BreakDeadTimeConfigTypeDef dead_time = {
        .DeadTime = 0x88, // (64 + 8) * 2 cycles
        .BreakState = TIM_BREAK_DISABLE,
        .BreakPolarity = TIM_BREAKPOLARITY_HIGH,
        .LockLevel = TIM_LOCKLEVEL_OFF,
        .AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE,
    };
    TRY(HAL_TIMEx_ConfigBreakDeadTime(&tim1, &dead_time));
    TRY(HAL_TIM_PWM_Start(&tim1, TIM_CHANNEL_1));
    TRY(HAL_TIMEx_PWMN_Start(&tim1, TIM_CHANNEL_1));
    pwm(&tim17, TIM17, 288, 36);
    TRY(HAL_TIM_PWM_Start(&tim17, TIM_CHANNEL_1));
    say("ready\n");
    for (;;)
        ;
}
