// The PY32L090's LCD controller with four COMs (PA13 to PA15 and PB0), SEG0 (PB5) and
// SEG1 (PB6) at 1/4 duty and 1/3 bias. SEG0 is lit with COM0 and COM2, and SEG1 with
// COM3. PA13 and PA14 are not for debugging here, as SWD is on PA4 and PA5.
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
            .ScanFreq = LCD_SCAN_FREQ_512HZ,
            .Mode = LCD_MODE_0,
            .DeadTime = LCD_DEAD_TIME_0,
            .ComSegDriveType = LCD_COMSEGDRIVE_TYPE_A,
            .BlinkFrequency = LCD_BLINK_FREQ_OFF,
            .VoltageSource = LCD_VOLTAGE_SOURCE_VCCA,
            .Duty = LCD_DUTY_1_4,
            .BiasSrc = LCD_BIAS_SOURCE_INTERNAL_RESISTANCE,
            .Bias = LCD_BIAS_1_3,
            .Contrast = LCD_CONTRASTLEVEL_0,
            .FastChargeCycle = LCD_FASTCHARGE_CYCLE_1_128,
        },
    };
    // A 0 enables a pin.
    LCD_SegComTypeDef pins = {.Seg0_31 = ~3U};
    pins.Seg32_39_Com0_7_t.Seg32_39_Com0_7 = 0xFFFFFFFF;
    pins.Seg32_39_Com0_7_t.SegComBit.Com0_3 = 0;
    start();
    TRY(HAL_RCC_OscConfig(&lsi));
    __HAL_RCC_PWR_CLK_ENABLE();
    HAL_PWR_EnableBkUpAccess();
    HAL_RCCEx_SetLSCSource(RCC_LSCSOURCE_LSI);
    __HAL_RCC_LCD_CLK_ENABLE();
    setup(GPIOA, GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    setup(GPIOB, GPIO_PIN_0 | GPIO_PIN_5 | GPIO_PIN_6, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    TRY(HAL_LCD_Init(&lcd));
    TRY(HAL_LCD_WaitForSOF(&lcd));
    TRY(HAL_LCD_SetSegCom(&lcd, &pins));
    TRY(HAL_LCD_Write(&lcd, LCD_RAM_REGISTER0, 0x0805));
    TRY(HAL_LCD_UpdateDisplayRequest(&lcd));
    say("shown\n");
    for (;;)
        ;
}
