// The same tour of the PY32F003, PY32F002A, PY32F002B and PY32L020: a W25Q16JV on
// SPI1, a 24LC256 on the I2C, PWM from TIM1, the ADC, and an echo by interrupt.
#include "bench.h"

#include <string.h>

#if defined(PY32F002Bx5) || defined(PY32L020x5)
#define SPI_PINS(mode) \
    setup(GPIOB, GPIO_PIN_0, mode, GPIO_PULLDOWN, GPIO_AF0_SPI1); \
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_1, mode, GPIO_PULLUP, GPIO_AF0_SPI1)
#define SELECT GPIOB, GPIO_PIN_1
#define I2C_PINS GPIOB, GPIO_PIN_3 | GPIO_PIN_4
#define I2C_AF GPIO_AF6_I2C1
#define PWM_PIN GPIOA, GPIO_PIN_5
#define PWM_AF GPIO_AF2_TIM1
#define PWM_START HAL_TIM_PWM_Start
#define ANALOG_PIN GPIOA, GPIO_PIN_4
#define ANALOG_CHANNEL ADC_CHANNEL_2
#else
#define SPI_PINS(mode) \
    setup(GPIOA, GPIO_PIN_5, mode, GPIO_PULLDOWN, GPIO_AF0_SPI1); \
    setup(GPIOA, GPIO_PIN_6 | GPIO_PIN_7, mode, GPIO_PULLUP, GPIO_AF0_SPI1)
#define SELECT GPIOA, GPIO_PIN_4
#ifdef PY32F002Ax5
#define I2C_PINS GPIOF, GPIO_PIN_0 | GPIO_PIN_1
#define I2C_AF GPIO_AF12_I2C
#else
#define I2C_PINS GPIOB, GPIO_PIN_6 | GPIO_PIN_7
#define I2C_AF GPIO_AF6_I2C
#endif
#define PWM_PIN GPIOA, GPIO_PIN_0
#define PWM_AF GPIO_AF14_TIM1
#define PWM_START HAL_TIMEx_PWMN_Start
#define ANALOG_PIN GPIOA, GPIO_PIN_1
#define ANALOG_CHANNEL ADC_CHANNEL_1
#endif

static volatile uint32_t received;

void USART1_IRQHandler(void) {
    HAL_UART_IRQHandler(&console);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart) {
    (void)uart;
    received = 1;
}

static void flash(void) {
    uint8_t instruction = 0x9F, id[3];
    SPI_HandleTypeDef spi = {
        .Instance = SPI1,
        .Init = {
            .Mode = SPI_MODE_MASTER,
            .Direction = SPI_DIRECTION_2LINES,
            .DataSize = SPI_DATASIZE_8BIT,
            .CLKPolarity = SPI_POLARITY_LOW,
            .CLKPhase = SPI_PHASE_1EDGE,
            .NSS = SPI_NSS_SOFT,
            .BaudRatePrescaler = SPI_BAUDRATEPRESCALER_8,
            .FirstBit = SPI_FIRSTBIT_MSB,
        },
    };
    setup(SELECT, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(SELECT, GPIO_PIN_SET);
    // The clock keeps its idle level while the HAL has the SPI off.
    SPI_PINS(GPIO_MODE_AF_PP);
    __HAL_RCC_SPI1_CLK_ENABLE();
    TRY(HAL_SPI_Init(&spi));
    HAL_GPIO_WritePin(SELECT, GPIO_PIN_RESET);
    TRY(HAL_SPI_Transmit(&spi, &instruction, 1, 10));
    TRY(HAL_SPI_Receive(&spi, id, sizeof id, 10));
    HAL_GPIO_WritePin(SELECT, GPIO_PIN_SET);
    report("maker", id[0]);
}

static void eeprom(void) {
    uint8_t bytes[8];
    I2C_HandleTypeDef i2c = {
        .Instance = I2C1,
        .Init = {
            .ClockSpeed = 100000,
            .DutyCycle = I2C_DUTYCYCLE_2,
            .GeneralCallMode = I2C_GENERALCALL_DISABLE,
            .NoStretchMode = I2C_NOSTRETCH_DISABLE,
        },
    };
    setup(I2C_PINS, GPIO_MODE_AF_OD, GPIO_PULLUP, I2C_AF);
    __HAL_RCC_I2C_CLK_ENABLE();
    TRY(HAL_I2C_Init(&i2c));
    TRY(HAL_I2C_Mem_Write(&i2c, 0xA0, 0, I2C_MEMADD_SIZE_16BIT, (uint8_t *)"PY32F00", 8, 10));
    TRY(HAL_I2C_IsDeviceReady(&i2c, 0xA0, 1000, 10));
    TRY(HAL_I2C_Mem_Read(&i2c, 0xA0, 0, I2C_MEMADD_SIZE_16BIT, bytes, 8, 10));
    EXPECT(memcmp(bytes, "PY32F00", 8) == 0);
    say("eeprom\n");
}

// 1 kHz, of which a quarter is high.
static void pwm(void) {
    static TIM_HandleTypeDef timer;
    TIM_OC_InitTypeDef quarter = {
        .OCMode = TIM_OCMODE_PWM1,
        .Pulse = 250,
        .OCPolarity = TIM_OCPOLARITY_HIGH,
        .OCNPolarity = TIM_OCNPOLARITY_HIGH,
        .OCIdleState = TIM_OCIDLESTATE_RESET,
        .OCNIdleState = TIM_OCNIDLESTATE_RESET,
    };
    setup(PWM_PIN, GPIO_MODE_AF_PP, GPIO_NOPULL, PWM_AF);
    __HAL_RCC_TIM1_CLK_ENABLE();
    timer.Instance = TIM1;
    timer.Init.Prescaler = SystemCoreClock / 1000000 - 1;
    timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    timer.Init.Period = 1000 - 1;
    timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    TRY(HAL_TIM_PWM_Init(&timer));
    TRY(HAL_TIM_PWM_ConfigChannel(&timer, &quarter, TIM_CHANNEL_1));
    TRY(PWM_START(&timer, TIM_CHANNEL_1));
}

static void analog(void) {
    ADC_HandleTypeDef adc = {
        .Instance = ADC1,
        .Init = {
            .ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4,
            .Resolution = ADC_RESOLUTION_12B,
            .DataAlign = ADC_DATAALIGN_RIGHT,
            .ScanConvMode = ADC_SCAN_DIRECTION_FORWARD,
            .EOCSelection = ADC_EOC_SINGLE_CONV,
            .ExternalTrigConv = ADC_SOFTWARE_START,
            .ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE,
            .Overrun = ADC_OVR_DATA_OVERWRITTEN,
            .SamplingTimeCommon = ADC_SAMPLETIME_239CYCLES_5,
        },
    };
    ADC_ChannelConfTypeDef channel = {.Channel = ANALOG_CHANNEL, .Rank = ADC_RANK_CHANNEL_NUMBER};
    setup(ANALOG_PIN, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    __HAL_RCC_ADC_CLK_ENABLE();
    TRY(HAL_ADC_Init(&adc));
    TRY(HAL_ADC_Calibration_Start(&adc));
    TRY(HAL_ADC_ConfigChannel(&adc, &channel));
    TRY(HAL_ADC_Start(&adc));
    TRY(HAL_ADC_PollForConversion(&adc, 10));
    report("adc", HAL_ADC_GetValue(&adc));
}

int main(void) {
    uint8_t bytes[4];
    start();
    flash();
    eeprom();
    analog();
    pwm();
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    TRY(HAL_UART_Receive_IT(&console, bytes, sizeof bytes));
    say("ready\n");
    AWAIT(received);
    TRY(HAL_UART_Transmit(&console, bytes, sizeof bytes, 100));
    for (;;)
        ;
}
