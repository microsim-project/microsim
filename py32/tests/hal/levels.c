// The PY32F032's ADC on PA0, PA4 and the outputs of both operational amplifiers
// by DMA, started by TIM3, against VCC and then VREFBUF at 2.048 V. OPA1 has
// twice PA9 on PA8, and OPA2 follows PB3 to PB4 through a wire to PA15.
#include "bench.h"

static ADC_HandleTypeDef adc;
static DMA_HandleTypeDef receiving;
static TIM_HandleTypeDef tim3;
static volatile uint32_t converted;

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *of) {
    (void)of;
    converted = 1;
}

static void channel(uint32_t channel, uint32_t rank) {
    ADC_ChannelConfTypeDef config = {
        .Channel = channel,
        .Rank = rank,
        .SamplingTime = ADC_SAMPLETIME_640CYCLES_5,
    };
    TRY(HAL_ADC_ConfigChannel(&adc, &config));
}

static void amplify(OPA_TypeDef *instance, uint32_t mode) {
    OPA_HandleTypeDef opa = {
        .Instance = instance,
        .Init = {
            .Mode = mode,
            .ExternalOutput = ENABLE,
            .PgaGain = OPA_PGA_GAIN_2,
            .BiasVoltage = OPA_BIASVOLTAGE_DISABLE,
        },
    };
    TRY(HAL_OPA_Init(&opa));
    TRY(HAL_OPA_Start(&opa));
}

// Two rounds of the channels.
static void measure(uint32_t reference, uint32_t clock) {
    static uint16_t results[8];
    TRY(HAL_ADC_DeInit(&adc));
    __HAL_RCC_ADC_CLK_ENABLE();
    adc.Init.ClockPrescaler = clock;
    TRY(HAL_ADC_Init(&adc));
    channel(ADC_CHANNEL_0, ADC_REGULAR_RANK_1);
    channel(ADC_CHANNEL_4, ADC_REGULAR_RANK_2);
    channel(ADC_CHANNEL_OPA1, ADC_REGULAR_RANK_3);
    channel(ADC_CHANNEL_OPA2, ADC_REGULAR_RANK_4);
    TRY(HAL_ADC_ConfigVrefBuf(&adc, reference));
    HAL_Delay(1);
    TRY(HAL_ADCEx_Calibration_Start(&adc, ADC_CALIBRATION_NUMBER_1));
    TRY(HAL_ADC_Start_DMA(&adc, (uint32_t *)results, 8));
    TRY(HAL_TIM_Base_Start(&tim3));
    AWAIT(converted);
    TRY(HAL_TIM_Base_Stop(&tim3));
    HAL_ADC_Stop_DMA(&adc);
    for (int i = 0; i < 8; i++)
        report("adc", results[i]);
}

int main(void) {
    start();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_VREFBUF_CLK_ENABLE();
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_4 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_15,
          GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    setup(GPIOB, GPIO_PIN_3 | GPIO_PIN_4, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    HAL_SYSCFG_EnableGPIOAnalog2(GPIOA, GPIO_PIN_9);
    __HAL_RCC_OPA1_CLK_ENABLE();
    __HAL_RCC_OPA2_CLK_ENABLE();
    amplify(OPA1, OPA_PGA_MODE);
    amplify(OPA2, OPA_STANDALONE_MODE);
    HAL_Delay(1);

    __HAL_RCC_TIM3_CLK_ENABLE();
    tim3.Instance = TIM3;
    tim3.Init.Prescaler = 72 - 1;
    tim3.Init.Period = 5000 - 1;
    TIM_MasterConfigTypeDef update = {.MasterOutputTrigger = TIM_TRGO_UPDATE};
    TRY(HAL_TIM_Base_Init(&tim3));
    TRY(HAL_TIMEx_MasterConfigSynchronization(&tim3, &update));

    __HAL_RCC_ADC_CLK_ENABLE();
    setup_dma(&receiving, DMA1_Channel1, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_ADC);
    receiving.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    receiving.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    TRY(HAL_DMA_Init(&receiving));
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    __HAL_LINKDMA(&adc, DMA_Handle, receiving);
    adc.Instance = ADC1;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    adc.Init.EOCSelection = ADC_EOC_SEQ_CONV;
    adc.Init.NbrOfConversion = 4;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    adc.Init.DMAContinuousRequests = DISABLE;
    adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    // At most 48 MHz, and with VREFBUF 2 MHz.
    measure(ADC_VREFBUF_VCCA, ADC_CLOCK_SYNC_PCLK_DIV4);
    measure(ADC_VREFBUF_2P048V, ADC_CLOCK_ASYNC_DIV64);
    for (;;)
        ;
}
