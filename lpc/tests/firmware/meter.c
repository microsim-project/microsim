/* The match output 3 of CTIMER0 has the ADC measure PIO0_23 and PIO0_10 every
 * millisecond, and DMA0 collects the results. The program reports the averages
 * of 8 of each over USART0, at 115200 baud on PIO0_30, as "4000 8000". */

#include <fsl_anactrl.h>
#include <fsl_ctimer.h>
#include <fsl_dma.h>
#include <fsl_lpadc.h>
#include <fsl_usart.h>

#include "board.h"

#define ANALOG (1u << 10)
#define TRIGGER 5
#define DMA_CHANNEL 21
#define RESULTS 16

static uint32_t results[RESULTS];
static volatile bool done;
static dma_handle_t handle;

static void collected(dma_handle_t *handle, void *data, bool ok, uint32_t interrupt) {
    (void)handle, (void)data, (void)interrupt;
    done = ok;
}

static void usart_init(void) {
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));
}

static void command_set(uint32_t command, uint32_t channel, uint32_t next) {
    lpadc_conv_command_config_t config;
    LPADC_GetDefaultConvCommandConfig(&config);
    config.channelNumber = channel;
    config.sampleTimeMode = kLPADC_SampleTimeADCK11;
    config.hardwareAverageMode = kLPADC_HardwareAverageCount4;
    config.conversionResolutionMode = kLPADC_ConversionResolutionHigh;
    config.chainedNextCommandNumber = next;
    LPADC_SetConvCommandConfig(ADC0, command, &config);
}

static void adc_init(void) {
    CLOCK_SetClkDiv(kCLOCK_DivAdcAsyncClk, 4, true);
    CLOCK_AttachClk(kFRO_HF_to_ADC_CLK);
    POWER_DisablePD(kPDRUNCFG_PD_LDOGPADC);
    CLOCK_EnableClock(kCLOCK_AnalogCtrl);
    ANACTRL_EnableVref1V(ANACTRL, true);

    lpadc_config_t config;
    LPADC_GetDefaultConfig(&config);
    config.enableAnalogPreliminary = true;
    config.powerLevelMode = kLPADC_PowerLevelAlt4;
    config.referenceVoltageSource = kLPADC_ReferenceVoltageAlt2;
    config.conversionAverageMode = kLPADC_ConversionAverage128;
    config.FIFO0Watermark = 2;
    LPADC_Init(ADC0, &config);
    LPADC_DoOffsetCalibration(ADC0);
    LPADC_DoAutoCalibration(ADC0);

    command_set(1, 0, 2);
    command_set(2, 1, 0);
    lpadc_conv_trigger_config_t trigger;
    LPADC_GetDefaultConvTriggerConfig(&trigger);
    trigger.targetCommandId = 1;
    trigger.enableHardwareTrigger = true;
    LPADC_SetConvTriggerConfig(ADC0, TRIGGER, &trigger);
    LPADC_EnableFIFO0WatermarkDMA(ADC0, true);
}

static void dma_init(void) {
    DMA_Init(DMA0);
    DMA_EnableChannel(DMA0, DMA_CHANNEL);
    DMA_CreateHandle(&handle, DMA0, DMA_CHANNEL);
    DMA_SetCallback(&handle, collected, NULL);
    dma_channel_config_t config;
    DMA_PrepareChannelTransfer(&config, (void *)&ADC0->RESFIFO[0], results,
                               DMA_CHANNEL_XFER(false, true, true, false, 4,
                                                kDMA_AddressInterleave0xWidth,
                                                kDMA_AddressInterleave1xWidth, sizeof results),
                               kDMA_PeripheralToMemory, NULL, NULL);
    DMA_SubmitChannelTransfer(&handle, &config);
    DMA_StartTransfer(&handle);
}

/* Toggle MAT3 every 500 us. */
static void timer_start(void) {
    CLOCK_AttachClk(kFRO_HF_to_CTIMER0);
    ctimer_config_t config;
    CTIMER_GetDefaultConfig(&config);
    CTIMER_Init(CTIMER0, &config);
    const ctimer_match_config_t match = {
        .matchValue = CORE_HZ / 2000 - 1,
        .enableCounterReset = true,
        .outControl = kCTIMER_Output_Toggle,
    };
    CTIMER_SetupMatch(CTIMER0, kCTIMER_Match_3, &match);
    CTIMER_StartTimer(CTIMER0);
}

/* Write the average of the results of `command`, and `end`. */
static void report(uint32_t command, char end) {
    uint32_t sum = 0;
    for (uint32_t i = 0; i < RESULTS; i++) {
        if ((results[i] & ADC_RESFIFO_CMDSRC_MASK) == ADC_RESFIFO_CMDSRC(command)) {
            sum += results[i] & ADC_RESFIFO_D_MASK;
        }
    }
    const uint32_t average = sum / (RESULTS / 2);
    uint8_t text[5];
    for (int i = 0; i < 4; i++) {
        text[i] = "0123456789ABCDEF"[average >> (12 - 4 * i) & 0xF];
    }
    text[4] = end;
    USART_WriteBlocking(USART0, text, sizeof text);
}

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 23, IOCON_FUNC0 | ANALOG);
    IOCON_PinMuxSet(IOCON, 0, 10, IOCON_FUNC0 | ANALOG);
    usart_init();
    adc_init();
    dma_init();
    timer_start();
    while (!done) {
    }
    report(1, ' ');
    report(2, '\n');
    while (true) {
        __WFI();
    }
}
