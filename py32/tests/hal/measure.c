// The PY32F031's ADC on PA0, PA4 and the output of OPA2 by DMA, started by TIM2,
// against VCC and then its own reference at 2.5 V. OPA2 follows PB3 to PB4
// through a wire to PA15. COMP1 compares PA1 with half of VCC by interrupt.
#include "bench.h"

static ADC_HandleTypeDef adc;
static COMP_HandleTypeDef comp;
static DMA_HandleTypeDef receiving;
static TIM_HandleTypeDef tim2;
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

void HAL_COMP_MspInit(COMP_HandleTypeDef *of) {
    (void)of;
    __HAL_RCC_COMP1_CLK_ENABLE();
}

static void channel(uint32_t channel, uint32_t rank) {
    ADC_ChannelConfTypeDef config = {
        .Channel = channel,
        .Rank = rank,
        .SamplingTime = ADC_SAMPLETIME_239CYCLES_5,
    };
    TRY(HAL_ADC_ConfigChannel(&adc, &config));
}

// Two rounds of the channels.
static void measure(uint32_t reference) {
    static uint16_t results[6];
    // From reset, as HAL_ADC_Stop_DMA leaves an error in the state when the DMA is
    // done, and then nothing calls HAL_ADC_ConvCpltCallback again.
    TRY(HAL_ADC_DeInit(&adc));
    TRY(HAL_ADC_Init(&adc));
    channel(ADC_CHANNEL_0, ADC_REGULAR_RANK_1);
    channel(ADC_CHANNEL_4, ADC_REGULAR_RANK_2);
    channel(ADC_CHANNEL_OPA2_VIN, ADC_REGULAR_RANK_3);
    TRY(HAL_ADC_ConfigVrefBuf(&adc, reference));
    HAL_Delay(1);
    TRY(HAL_ADC_Calibration_Start(&adc));
    TRY(HAL_ADC_Start_DMA(&adc, (uint32_t *)results, 6));
    TRY(HAL_TIM_Base_Start(&tim2));
    AWAIT(converted);
    TRY(HAL_TIM_Base_Stop(&tim2));
    HAL_ADC_Stop_DMA(&adc);
    for (int i = 0; i < 6; i++)
        report("adc", results[i]);
}

int main(void) {
    start();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_EnableGPIOAnalog2(GPIOA, GPIO_PIN_1);
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_15, GPIO_MODE_ANALOG,
          GPIO_NOPULL, 0);
    setup(GPIOB, GPIO_PIN_3 | GPIO_PIN_4, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);

    OPA_HandleTypeDef opa = {.Instance = OPA, .Init.Part = OPA2};
    __HAL_RCC_OPA_CLK_ENABLE();
    TRY(HAL_OPA_Init(&opa));
    TRY(HAL_OPA_Start(&opa));
    HAL_Delay(1);

    __HAL_RCC_TIM2_CLK_ENABLE();
    tim2.Instance = TIM2;
    tim2.Init.Period = 72000 - 1;
    TIM_MasterConfigTypeDef update = {.MasterOutputTrigger = TIM_TRGO_UPDATE};
    TRY(HAL_TIM_Base_Init(&tim2));
    TRY(HAL_TIMEx_MasterConfigSynchronization(&tim2, &update));

    __HAL_RCC_ADC_CLK_ENABLE();
    setup_dma(&receiving, DMA1_Channel1, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_ADC);
    receiving.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    receiving.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    TRY(HAL_DMA_Init(&receiving));
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    __HAL_LINKDMA(&adc, DMA_Handle, receiving);
    adc.Instance = ADC1;
    adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV8;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_DIRECTION_FORWARD;
    adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T2_TRGO;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    adc.Init.DMAContinuousRequests = ENABLE;
    adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    measure(ADC_VREFBUF_VCCA);
    measure(ADC_VREFBUF_2P5V);

    comp.Instance = COMP1;
    comp.Init.InputPlus = COMP_INPUT_PLUS_IO2;
    comp.Init.InputMinus = COMP_INPUT_MINUS_IO6;
    comp.Init.VrefSrc = COMP_VREFCMP_SOURCE_VCC;
    comp.Init.VrefDiv = COMP_VREFCMP_DIV_32_64VREFCMP;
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
