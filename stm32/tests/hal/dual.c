// The U5A5's ADC1 and ADC2 together, at 14 bits, with the HAL's driver of its
// dual modes. They convert PC0 and PC1 at the same time, and then PC0 in turn.
// One channel of the DMA takes both results at once.
#include "bench.h"

#define PAIRS 4

static ADC_HandleTypeDef master, slave;
static DMA_HandleTypeDef dma;
static uint32_t pairs[PAIRS];
static volatile uint32_t finished;

void GPDMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&dma);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *of) {
    (void)of;
    finished = 1;
}

static void start_adc(ADC_HandleTypeDef *adc, ADC_TypeDef *instance, uint32_t input) {
    adc->Instance = instance;
    // The 16 MHz of the crystal.
    adc->Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
    adc->Init.Resolution = ADC_RESOLUTION_14B;
    adc->Init.DataAlign = ADC_DATAALIGN_RIGHT;
    adc->Init.ScanConvMode = ADC_SCAN_DISABLE;
    adc->Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    adc->Init.ContinuousConvMode = ENABLE;
    adc->Init.NbrOfConversion = 1;
    adc->Init.ExternalTrigConv = ADC_SOFTWARE_START;
    adc->Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    adc->Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    // With one channel for both ADCs, "OVRMOD must be set": ES0553 rev 6
    // erratum 2.8.3.
    adc->Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    adc->Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
    TRY(HAL_ADC_Init(adc));
    ADC_ChannelConfTypeDef channel = {
        .Channel = input,
        .Rank = ADC_REGULAR_RANK_1,
        .SamplingTime = ADC_SAMPLETIME_12CYCLES,
        .SingleDiff = ADC_SINGLE_ENDED,
        .OffsetNumber = ADC_OFFSET_NONE,
    };
    TRY(HAL_ADC_ConfigChannel(adc, &channel));
}

// Report what both make of their inputs in `mode`.
static void convert(const char *name, uint32_t mode, uint32_t first, uint32_t second) {
    start_adc(&master, ADC1, first);
    start_adc(&slave, ADC2, second);
    finished = 0;
    ADC_MultiModeTypeDef both = {
        .Mode = mode,
        .DualModeData = ADC_DUALMODEDATAFORMAT_32_10_BITS,
        // After the 12 cycles of sampling, within the 17 of a conversion.
        .TwoSamplingDelay = ADC_TWOSAMPLINGDELAY_5CYCLES,
    };
    TRY(HAL_ADCEx_MultiModeConfigChannel(&master, &both));
    // ADC2 is ready once ADRDY is set (RM0456 rev 7 section 33.4.9), for which
    // HAL_ADCEx_MultiModeStart_DMA does not wait.
    TRY(ADC_Enable(&slave));
    while (!__HAL_ADC_GET_FLAG(&slave, ADC_FLAG_RDY))
        ;
    TRY(HAL_ADCEx_MultiModeStart_DMA(&master, pairs, PAIRS));
    AWAIT(finished);
    // It stops both ADCs, but aborts the DMA's channel too, which is done by
    // itself. So it returns an error, and with that in the state the HAL calls
    // no HAL_ADC_ConvCpltCallback again.
    (void)HAL_ADCEx_MultiModeStop_DMA(&master);
    __HAL_ADC_RESET_HANDLE_STATE(&master);
    say(name);
    for (int i = 0; i < PAIRS; i++) {
        report("adc1", pairs[i] & 0xFFFF);
        report("adc2", pairs[i] >> 16);
    }
}

int main(void) {
    start();
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_ADCDAC,
        .AdcDacClockSelection = RCC_ADCDACCLKSOURCE_HSE,
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    HAL_PWREx_EnableVddA();
    __HAL_RCC_ADC12_CLK_ENABLE();
    setup(GPIOC, GPIO_PIN_0 | GPIO_PIN_1, GPIO_MODE_ANALOG, GPIO_NOPULL, 0);

    dma.Instance = GPDMA1_Channel1;
    dma.Init.Request = GPDMA1_REQUEST_ADC1;
    dma.Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
    dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
    dma.Init.SrcInc = DMA_SINC_FIXED;
    dma.Init.DestInc = DMA_DINC_INCREMENTED;
    dma.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
    dma.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
    dma.Init.Priority = DMA_HIGH_PRIORITY;
    dma.Init.SrcBurstLength = dma.Init.DestBurstLength = 1;
    dma.Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0;
    dma.Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
    dma.Init.Mode = DMA_NORMAL;
    __HAL_RCC_GPDMA1_CLK_ENABLE();
    TRY(HAL_DMA_Init(&dma));
    __HAL_LINKDMA(&master, DMA_Handle, dma);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);

    // "To run the calibration, set DUAL[4:0] = 0b00000": RM0456 rev 7 section
    // 33.4.8. HAL_ADCEx_MultiModeStop_DMA leaves DUAL as it is.
    start_adc(&master, ADC1, ADC_CHANNEL_1);
    start_adc(&slave, ADC2, ADC_CHANNEL_2);
    TRY(HAL_ADCEx_Calibration_Start(&master, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED));
    TRY(HAL_ADCEx_Calibration_Start(&slave, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED));
    convert("simultaneous\n", ADC_DUALMODE_REGSIMULT, ADC_CHANNEL_1, ADC_CHANNEL_2);
    convert("interleaved\n", ADC_DUALMODE_INTERL, ADC_CHANNEL_1, ADC_CHANNEL_1);
    for (;;)
        ;
}
