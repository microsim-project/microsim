// The LCD controller with four COMs (PA9 to PA12), SEG0 (PA8) and SEG1 (PC9) at
// 1/4 duty and 1/3 bias. SEG0 is lit with COM0 and COM2, and SEG1 with COM3. The
// COMs take the pins of the console, so what goes wrong shows on the display.
// The PY32F040-E has its COMs on PA8, PA9, PA10 and PF5 and SEG0 on PA11.
#include "bench.h"

int main(void) {
    RCC_OscInitTypeDef lsi = {
        .OscillatorType = RCC_OSCILLATORTYPE_LSI,
        .LSIState = RCC_LSI_ON,
        .PLL.PLLState = RCC_PLL_NONE,
    };
    LCD_HandleTypeDef lcd = {
        .Instance = LCD,
        .Init = {
            .Contrast = LCD_CONTRASTLEVEL_0,
            .BiasSrc = LCD_BIAS_SRC_IN_RES_HIGH_POWER,
            .Duty = LCD_DUTY_1_4,
            .Bias = LCD_BIAS_1_3,
            .ScanFre = LCD_SCAN_FRE_512HZ,
            .Mode = LCD_MODE_0,
        },
    };
    // A 0 enables a pin.
    LCD_SegComTypeDef pins = {.Seg0_31 = ~3U};
    pins.Seg32_39_Com0_7_t.Seg32_39_Com0_7 = 0xFFFFFFFF;
    pins.Seg32_39_Com0_7_t.SegComBit.Com0_3 = 0;
    pins.Seg32_39_Com0_7_t.SegComBit.Mux = 0;
    start();
    TRY(HAL_RCC_OscConfig(&lsi));
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    HAL_RCCEx_EnableLSCO(RCC_LSCOSOURCE_LSI);
    __HAL_RCC_LCD_CLK_ENABLE();
    setup(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12,
          GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    setup(GPIOC, GPIO_PIN_9, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
#ifdef PY32F040ExB
    setup(GPIOF, GPIO_PIN_5, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
#endif
    TRY(HAL_LCD_Init(&lcd));
    TRY(HAL_LCD_SetSegCom(&lcd, &pins));
    TRY(HAL_LCD_Write(&lcd, LCD_RAM_REGISTER0, 0x0805));
    for (;;)
        ;
}
