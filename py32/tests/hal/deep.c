// Deep_stop mode of the PY32L020 at the HSI's 48 MHz, with PA5 low while it
// lasts, left by a falling edge on PA0, and by the LPTIM on the LSE after 50 ms
// by an interrupt and once more by an event.
#include "bench.h"

static LPTIM_HandleTypeDef lptim;

void EXTI0_1_IRQHandler(void) {
    HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

void LPTIM1_IRQHandler(void) {
    HAL_LPTIM_IRQHandler(&lptim);
}

static void stop(uint8_t entry, const char *reason) {
    HAL_SuspendTick();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_PWR_EnterSTOPMode(PWR_DEEPLOWPOWERREGULATOR_ON, entry);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_ResumeTick();
    say(reason);
}

int main(void) {
    start();
    setup(GPIOA, GPIO_PIN_5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    setup(GPIOA, GPIO_PIN_0, GPIO_MODE_IT_FALLING, GPIO_PULLUP, 0);
    HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
    __HAL_RCC_PWR_CLK_ENABLE();
    stop(PWR_STOPENTRY_WFI, "pin\n");

    RCC_OscInitTypeDef lse = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSE,
        .LSEState = RCC_LSE_ON,
        .LSEDriver = RCC_LSEDRIVE_MEDIUM,
    };
    TRY(HAL_RCC_OscConfig(&lse));
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_LPTIM,
        .LptimClockSelection = RCC_LPTIMCLKSOURCE_LSE,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));
    __HAL_RCC_LPTIM_CLK_ENABLE();
    lptim.Instance = LPTIM;
    lptim.Init.Prescaler = LPTIM_PRESCALER_DIV32;
    lptim.Init.UpdateMode = LPTIM_UPDATE_IMMEDIATE;
    TRY(HAL_LPTIM_Init(&lptim));
    HAL_NVIC_EnableIRQ(LPTIM1_IRQn);
    TRY(HAL_LPTIM_SetOnce_Start_IT(&lptim, 50));
    stop(PWR_STOPENTRY_WFI, "lptim\n");

    HAL_NVIC_DisableIRQ(LPTIM1_IRQn);
    EXTI->IMR &= ~EXTI_IMR_IM29;
    EXTI->EMR |= EXTI_EMR_EM29;
    TRY(HAL_LPTIM_SetOnce_Stop_IT(&lptim));
    TRY(HAL_LPTIM_SetOnce_Start_IT(&lptim, 50));
    stop(PWR_STOPENTRY_WFE, "event\n");
    for (;;)
        ;
}
