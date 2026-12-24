// The ADC on PA0 and PA4 by DMA, started by TIM15, first against VCC and then
// against the 2.66 V of its own reference. OPA2 follows PA7 to PA5 through a wire
// to PA6, COMP2 compares PA3 with VREFINT by interrupt, and the divider divides.
#include "bench.h"

static ADC_HandleTypeDef adc;
static COMP_HandleTypeDef comp;
static DMA_HandleTypeDef receiving;
static TIM_HandleTypeDef tim15;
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

// Two rounds of PA0, PA4 and the output of OPA2.
static void measure(uint32_t reference) {
    static uint16_t results[6];
    // From reset, as HAL_ADC_Start_DMA otherwise writes the same to ADC_CR2 again,
    // which can start a conversion.
    TRY(HAL_ADC_DeInit(&adc));
    TRY(HAL_ADC_Init(&adc));
    channel(ADC_CHANNEL_0, ADC_REGULAR_RANK_1);
    channel(ADC_CHANNEL_4, ADC_REGULAR_RANK_2);
    channel(ADC_CHANNEL_OPA2_VIN, ADC_REGULAR_RANK_3);
    TRY(HAL_ADC_ConfigVrefBuf(&adc, reference));
    HAL_Delay(1);
    TRY(HAL_ADCEx_Calibration_Start(&adc));
    TRY(HAL_ADC_Start_DMA(&adc, (uint32_t *)results, 6));
    TRY(HAL_TIM_Base_Start(&tim15));
    AWAIT(converted);
    TRY(HAL_TIM_Base_Stop(&tim15));
    HAL_ADC_Stop_DMA(&adc);
    for (int i = 0; i < 6; i++)
        report("adc", results[i]);
}

int main(void) {
    start();
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7,
          GPIO_MODE_ANALOG, GPIO_NOPULL, 0);

    OPA_HandleTypeDef opa = {.Instance = OPA, .Init.Part = OPA2};
    __HAL_RCC_OPA_CLK_ENABLE();
    TRY(HAL_OPA_Init(&opa));
    TRY(HAL_OPA_Start(&opa));
    HAL_Delay(1);

    __HAL_RCC_TIM15_CLK_ENABLE();
    tim15.Instance = TIM15;
    tim15.Init.Prescaler = 71;
    tim15.Init.Period = 999;
    TIM_MasterConfigTypeDef update = {.MasterOutputTrigger = TIM_TRGO_UPDATE};
    TRY(HAL_TIM_Base_Init(&tim15));
    TRY(HAL_TIMEx_MasterConfigSynchronization(&tim15, &update));

    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_ADC,
        .ADCClockSelection = RCC_ADCCLKSOURCE_PCLK_DIV4,
    };
    __HAL_RCC_ADC_CLK_ENABLE();
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    setup_dma(&receiving, DMA1_Channel1, DMA_PERIPH_TO_MEMORY, DMA_CHANNEL_MAP_ADC1);
    receiving.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    receiving.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    TRY(HAL_DMA_Init(&receiving));
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
    __HAL_LINKDMA(&adc, DMA_Handle, receiving);
    adc.Instance = ADC1;
    adc.Init.Resolution = ADC_RESOLUTION_12B;
    adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc.Init.ScanConvMode = ADC_SCAN_ENABLE;
    adc.Init.NbrOfConversion = 3;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T15_TRGO;
    measure(ADC_VREFBUF_VCCA);
    measure(ADC_VREFBUF_2P66V);

    comp.Instance = COMP2;
    comp.Init.InputPlus = COMP_INPUT_PLUS_IO3;
    comp.Init.InputMinus = COMP_INPUT_MINUS_IO13;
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

    DIV_HandleTypeDef divider = {.Instance = DIV};
    DIV_CalculatedTypeDef division = {
        .Sign = DIV_MODE_SIGNED,
        .Dividend = -1000000,
        .Divisor = 997,
    };
    __HAL_RCC_DIV_CLK_ENABLE();
    TRY(HAL_DIV_Init(&divider));
    TRY(HAL_DIV_Calculate(&divider, &division));
    report("quotient", -(int32_t)division.Quotient);
    report("remainder", -(int32_t)division.Remainder);
    for (;;)
        ;
}
