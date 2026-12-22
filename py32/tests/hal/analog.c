// The ADC on PA0, PA4 and VREFINT, once each and then two channels by DMA, and
// COMP1 comparing PA1 with VREFINT, by interrupt.
#include "bench.h"

static ADC_HandleTypeDef adc;
static COMP_HandleTypeDef comp;
static DMA_HandleTypeDef receiving;
static volatile uint32_t converted, crossed;

void DMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receiving);
}

void ADC_COMP_IRQHandler(void) {
    HAL_COMP_IRQHandler(&comp);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *of) {
    (void)of;
    converted = 1;
}

void HAL_COMP_TriggerCallback(COMP_HandleTypeDef *of) {
    (void)of;
    crossed = 1;
}

// As Puya's examples do it.
void HAL_COMP_MspInit(COMP_HandleTypeDef *of) {
    (void)of;
    __HAL_RCC_COMP1_CLK_ENABLE();
    __HAL_RCC_COMP2_CLK_ENABLE();
}

static void channel(uint32_t channel, uint32_t rank) {
    ADC_ChannelConfTypeDef config = {
        .Channel = channel,
        .Rank = rank,
        .SamplingTime = ADC_SAMPLETIME_239CYCLES_5,
    };
    TRY(HAL_ADC_ConfigChannel(&adc, &config));
}

static uint32_t convert(uint32_t number) {
    channel(number, ADC_RANK_CHANNEL_NUMBER);
    TRY(HAL_ADC_Start(&adc));
    TRY(HAL_ADC_PollForConversion(&adc, 10));
    uint32_t result = HAL_ADC_GetValue(&adc);
    TRY(HAL_ADC_Stop(&adc));
    channel(number, ADC_RANK_NONE);
    return result;
}

int main(void) {
    static uint16_t results[4];
    start();
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    __HAL_RCC_ADC_CLK_ENABLE();
    adc.Instance = ADC1;
    adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
    adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc.Init.LowPowerAutoWait = DISABLE;
    adc.Init.ContinuousConvMode = DISABLE;
    adc.Init.DiscontinuousConvMode = DISABLE;
    adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc.Init.DMAContinuousRequests = DISABLE;
    adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    adc.Init.SamplingTimeCommon = ADC_SAMPLETIME_239CYCLES_5;
    TRY(HAL_ADC_Init(&adc));
    TRY(HAL_ADC_Calibration_Start(&adc));
    report("PA0", convert(ADC_CHANNEL_0));
    report("PA4", convert(ADC_CHANNEL_4));
    report("VREFINT", convert(ADC_CHANNEL_VREFINT));

    setup_dma(&receiving, DMA1_Channel1, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_ADC);
    receiving.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    receiving.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    TRY(HAL_DMA_Init(&receiving));
    __HAL_LINKDMA(&adc, DMA_Handle, receiving);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    adc.Init.ContinuousConvMode = ENABLE;
    TRY(HAL_ADC_Init(&adc));
    channel(ADC_CHANNEL_0, ADC_RANK_CHANNEL_NUMBER);
    channel(ADC_CHANNEL_4, ADC_RANK_CHANNEL_NUMBER);
    TRY(HAL_ADC_Start_DMA(&adc, (uint32_t *)results, 4));
    AWAIT(converted);
    // It stops the ADC but returns HAL_ERROR, as the DMA is already done.
    HAL_ADC_Stop_DMA(&adc);
    for (int i = 0; i < 4; i++)
        report("dma", results[i]);

    comp.Instance = COMP1;
    comp.Init.InputPlus = COMP_INPUT_PLUS_IO3;
    comp.Init.InputMinus = COMP_INPUT_MINUS_VREFINT;
    comp.Init.Mode = COMP_POWERMODE_HIGHSPEED;
    comp.Init.Hysteresis = COMP_HYSTERESIS_DISABLE;
    comp.Init.OutputPol = COMP_OUTPUTPOL_NONINVERTED;
    comp.Init.WindowMode = COMP_WINDOWMODE_DISABLE;
    comp.Init.TriggerMode = COMP_TRIGGERMODE_IT_RISING;
    TRY(HAL_COMP_Init(&comp));
    HAL_NVIC_EnableIRQ(ADC_COMP_IRQn);
    TRY(HAL_COMP_Start(&comp));
    HAL_Delay(1);
    EXPECT(HAL_COMP_GetOutputLevel(&comp) == COMP_OUTPUT_LEVEL_LOW);
    say("low\n");
    AWAIT(crossed);
    EXPECT(HAL_COMP_GetOutputLevel(&comp) == COMP_OUTPUT_LEVEL_HIGH);
    say("high\n");
    for (;;)
        ;
}
