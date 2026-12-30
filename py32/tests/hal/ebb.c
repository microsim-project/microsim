// The PY32F032 with little power, from the HSI's 8 MHz. COMP1 wakes it from Stop
// mode, with PA5 low while that lasts, when PA1 rises past half of VCC. Then PA5
// toggles every 3 ms in low-power run mode at 2 MHz.
#include "bench.h"

static COMP_HandleTypeDef comp;
static volatile uint32_t crossed;

void COMP1_2_IRQHandler(void) {
    HAL_COMP_IRQHandler(&comp);
}

void HAL_COMP_TriggerCallback(COMP_HandleTypeDef *of) {
    (void)of;
    crossed++;
}

static void divide(uint32_t divider) {
    RCC_OscInitTypeDef hsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_HSI,
        .HSIState = RCC_HSI_ON,
        .HSIDiv = divider,
        .HSICalibrationValue = RCC_HSICALIBRATION_8MHz,
        .PLL = {.PLLState = RCC_PLL_OFF},
    };
    TRY(HAL_RCC_OscConfig(&hsi));
    RCC_ClkInitTypeDef clock = {
        .ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK,
        .SYSCLKSource = RCC_SYSCLKSOURCE_HSISYS,
        .AHBCLKDivider = RCC_SYSCLK_DIV1,
    };
    TRY(HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_0));
}

int main(void) {
    TRY(HAL_Init());
    setup(GPIOA, CONSOLE_PINS, GPIO_MODE_AF_PP, GPIO_PULLUP, CONSOLE_AF);
    CONSOLE_CLK_ENABLE();
    console.Instance = CONSOLE;
    console.Init.BaudRate = 115200;
    console.Init.WordLength = UART_WORDLENGTH_8B;
    TRY(HAL_UART_Init(&console));
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    setup(GPIOA, GPIO_PIN_5, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    __HAL_RCC_PWR_CLK_ENABLE();

    // In Stop mode the comparator has the LSI.
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL = {.PLLState = RCC_PLL_NONE},
    };
    TRY(HAL_RCC_OscConfig(&lsi));
    HAL_RCCEx_SetLSCSource(RCC_LSCSOURCE_LSI);
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_COMP1,
        .Comp1ClockSelection = RCC_COMP1CLKSOURCE_LSC,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));
    setup(GPIOA, GPIO_PIN_1, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    __HAL_RCC_COMP1_CLK_ENABLE();
    comp.Instance = COMP1;
    comp.Init.InputPlus = COMP_INPUT_PLUS_IO2;
    comp.Init.InputMinus = COMP_INPUT_MINUS_COMP1_VREFCMP;
    comp.Init.VrefSrc = COMP_VREF_SOURCE_VCC;
    comp.Init.VrefDiv = COMP_VREFCMP_DIV_32_64VREFCMP;
    comp.Init.Mode = COMP_POWERMODE_MEDIUMSPEED;
    comp.Init.Hysteresis = COMP_HYSTERESIS_DISABLE;
    comp.Init.OutputPol = COMP_OUTPUTPOL_NONINVERTED;
    comp.Init.WindowMode = COMP_WINDOWMODE_DISABLE;
    comp.Init.BlankingSrce = COMP_BLANKINGSRC_NONE;
    comp.Init.TimAndExtiOutSel = COMP_TIM_EXTI_OUT_FILTER;
    comp.Init.TriggerMode = COMP_TRIGGERMODE_IT_RISING;
    TRY(HAL_COMP_Init(&comp));
    HAL_NVIC_EnableIRQ(COMP1_2_IRQn);
    TRY(HAL_COMP_Start(&comp));
    HAL_Delay(1);
    EXPECT(HAL_COMP_GetOutputLevel(&comp) == COMP_OUTPUT_LEVEL_LOW);
    EXPECT(crossed == 0);
    say("stop\n");
    HAL_SuspendTick();
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_PWR_EnterSTOPMode(PWR_DEEPLOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_ResumeTick();
    EXPECT(crossed == 1);
    say("awake\n");
    TRY(HAL_COMP_Stop(&comp));

    divide(RCC_HSI_DIV4);
    HAL_PWREx_SetVoltageRegulatorMode(PWR_VOLTAGE_REGULATOR_MODE_LPR);
    HAL_PWREx_EnableLowPowerRunMode();
    for (int i = 0; i < 6; i++) {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        HAL_Delay(2); // It waits for a tick more.
    }
    TRY(HAL_PWREx_DisableLowPowerRunMode());
    divide(RCC_HSI_DIV1);
    say("run\n");
    for (;;)
        ;
}
