// The PY32L090's analogue parts. The DAC puts 1.65 V on PC6, which a wire takes to
// PC2, and the operational amplifier follows it to PC8, with a wire back to PC1. The
// ADC measures PA2, PA3 and the amplifier by DMA, started by TIM3, against VREFP and
// then VREFBUF at 2.048 V. COMP1 interrupts when PD0 passes half of VCC.
#include "bench.h"

static ADC_HandleTypeDef adc;
static DMA_HandleTypeDef receiving;
static TIM_HandleTypeDef tim3;
static COMP_HandleTypeDef comp;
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
    crossed++;
}

static void channel(uint32_t channel, uint32_t rank) {
    ADC_ChannelConfTypeDef config = {
        .Channel = channel,
        .Rank = rank,
        .SamplingTime = ADC_SAMPLETIME_640CYCLES_5,
        .SingleDiff = ADC_SINGLE_ENDED,
        .OffsetNumber = ADC_OFFSET_NONE,
    };
    TRY(HAL_ADC_ConfigChannel(&adc, &config));
}

// Two rounds of the channels.
static void measure(uint32_t reference, uint32_t clock) {
    static uint16_t results[6];
    TRY(HAL_ADC_DeInit(&adc));
    __HAL_RCC_ADC_CLK_ENABLE();
    adc.Init.ClockPrescaler = clock;
    TRY(HAL_ADC_Init(&adc));
    channel(ADC_CHANNEL_2, ADC_REGULAR_RANK_1);
    channel(ADC_CHANNEL_3, ADC_REGULAR_RANK_2);
    channel(ADC_CHANNEL_OPA, ADC_REGULAR_RANK_3);
    TRY(HAL_ADC_ConfigVrefBuf(&adc, reference));
    HAL_Delay(5);
    TRY(HAL_ADCEx_Calibration_Start(&adc, ADC_CALIBRATION_NUMBER_1));
    TRY(HAL_ADC_Start_DMA(&adc, (uint32_t *)results, 6));
    TRY(HAL_TIM_Base_Start(&tim3));
    AWAIT(converted);
    TRY(HAL_TIM_Base_Stop(&tim3));
    HAL_ADC_Stop_DMA(&adc);
    for (int i = 0; i < 6; i++)
        report("adc", results[i]);
}

static void convert_and_follow(void) {
    DAC_HandleTypeDef dac = {.Instance = DAC};
    DAC_ChannelConfTypeDef config = {
        .DAC_Trigger = DAC_TRIGGER_SOFTWARE,
        .DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE,
        .DAC_OutputSelect = DAC_OUTPUTSELECT_GPIO,
        .DAC_VrefSrc = DAC_VREFSRC_VREFP,
    };
    __HAL_RCC_DAC_CLK_ENABLE();
    TRY(HAL_DAC_Init(&dac));
    TRY(HAL_DAC_ConfigChannel(&dac, &config, DAC_CHANNEL_1));
    TRY(HAL_DAC_SetValue(&dac, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0x800));
    TRY(HAL_DAC_Start(&dac, DAC_CHANNEL_1));
    HAL_Delay(1);

    OPA_HandleTypeDef opa = {
        .Instance = OPA,
        .Init = {
            .InputPlus = OPA_INPUT_PLUS_IO1,
            .InputMinus = OPA_INPUT_MINUS_IO1,
            .OutputSel = OPA_OUTPUT_SEL_IO2,
        },
    };
    __HAL_RCC_OPA_CLK_ENABLE();
    TRY(HAL_OPA_Init(&opa));
    TRY(HAL_OPA_Start(&opa));
    HAL_Delay(1);
}

static void compare(void) {
    __HAL_RCC_COMP1_CLK_ENABLE();
    comp.Instance = COMP1;
    comp.Init.InputPlus = COMP_INPUT_PLUS_IO1;
    comp.Init.InputMinus = COMP_INPUT_MINUS_VREFCMP;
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
    HAL_NVIC_EnableIRQ(ADC_COMP_IRQn);
    TRY(HAL_COMP_Start(&comp));
    HAL_Delay(1);
    EXPECT(HAL_COMP_GetOutputLevel(&comp) == COMP_OUTPUT_LEVEL_LOW);
    EXPECT(crossed == 0);
    say("low\n");
    AWAIT(crossed);
    EXPECT(HAL_COMP_GetOutputLevel(&comp) == COMP_OUTPUT_LEVEL_HIGH);
    say("high\n");
}

int main(void) {
    const uint32_t amplifier = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_8;
    start();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_VREFBUF_CLK_ENABLE();
    setup(GPIOA, GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    setup(GPIOC, GPIO_PIN_6 | amplifier, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    setup(GPIOD, GPIO_PIN_0, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);
    HAL_SYSCFG_EnableGPIOAnalog2(GPIOC, amplifier);
    HAL_SYSCFG_EnableGPIOAnalog2(GPIOD, GPIO_PIN_0);
    convert_and_follow();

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
    adc.Init.NbrOfConversion = 3;
    adc.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T3_TRGO;
    adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    adc.Init.DMAContinuousRequests = DISABLE;
    adc.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    measure(ADC_VREFBUF_VCCA, ADC_CLOCK_SYNC_PCLK_DIV4);
    measure(ADC_VREFBUF_2P048V, ADC_CLOCK_ASYNC_DIV16);
    compare();
    for (;;)
        ;
}
