/* The PLU gives the parity of three pins on PIO0_27, and has its interrupt set
 * PIO1_4 the first time that it is odd. The interrupt of the comparator has
 * PIO1_6 follow whether PIO0_0 is above half of the supply. The program reports
 * the CRC-32 of "123456789" over USART0, at 115200 baud on PIO0_30. */

#include <fsl_cmp.h>
#include <fsl_crc.h>
#include <fsl_plu.h>
#include <fsl_usart.h>

#include "board.h"

#define ANALOG (1u << 10)
#define COMPARED (1u << 6)
#define COUNTED (1u << 4)

static const plu_wakeint_config_t filtered = {
    .filterMode = kPLU_WAKEINT_FILTER_MODE_1_CLK_PERIOD,
    .clockSource = kPLU_WAKEINT_FILTER_CLK_SRC_12MHZ_FRO,
};

void ACMP_IRQHandler(void) {
    CMP_ClearInterrupt();
    GPIO_PinWrite(GPIO, 1, 6, CMP_GetOutput());
}

/* It is requested for as long as the output is high, and the filter holds it
 * for a while after. */
void PLU_IRQHandler(void) {
    DisableIRQ(PLU_IRQn);
    GPIO_PortToggle(GPIO, 1, COUNTED);
}

static void comparator_init(void) {
    cmp_config_t config;
    CMP_GetDefaultConfig(&config);
    POWER_DisablePD(kPDRUNCFG_PD_COMP);
    CMP_Init(&config);
    const cmp_vref_config_t vref = {.vrefSource = KCMP_VREFSourceVDDA, .vrefValue = 16};
    CMP_SetVREF(&vref);
    CMP_SetInputChannels(kCMP_Input1, kCMP_InputVREF);
    SDK_DelayAtLeastUs(10, CORE_HZ);
    CMP_EnableInterrupt(kCMP_EdgeRisingFalling);
    EnableIRQ(ACMP_IRQn);
}

static void plu_init(void) {
    PLU_Init(PLU);
    PLU_SetLutInputSource(PLU, kPLU_LUT_4, kPLU_LUT_IN_0, kPLU_LUT_IN_SRC_PLU_IN_0);
    PLU_SetLutInputSource(PLU, kPLU_LUT_4, kPLU_LUT_IN_1, kPLU_LUT_IN_SRC_PLU_IN_1);
    PLU_SetLutTruthTable(PLU, kPLU_LUT_4, 0x6);
    PLU_SetLutInputSource(PLU, kPLU_LUT_1, kPLU_LUT_IN_0, kPLU_LUT_IN_SRC_LUT_OUT_4);
    PLU_SetLutInputSource(PLU, kPLU_LUT_1, kPLU_LUT_IN_1, kPLU_LUT_IN_SRC_PLU_IN_2);
    PLU_SetLutTruthTable(PLU, kPLU_LUT_1, 0x6);
    PLU_SetOutputSource(PLU, kPLU_OUTPUT_0, kPLU_OUT_SRC_LUT_1);
    SYSCON->CLOCK_CTRL |= SYSCON_CLOCK_CTRL_PLU_DEGLITCH_CLK_ENA_MASK;
    PLU_EnableWakeIntRequest(PLU, kPLU_OUTPUT_0_INTERRUPT_MASK, &filtered);
    EnableIRQ(PLU_IRQn);
}

static uint32_t crc(void) {
    const crc_config_t config = {
        .polynomial = kCRC_Polynomial_CRC_32,
        .reverseIn = true,
        .reverseOut = true,
        .complementOut = true,
        .seed = 0xFFFFFFFF,
    };
    CRC_Init(CRC_ENGINE, &config);
    CRC_WriteData(CRC_ENGINE, (const uint8_t *)"123456789", 9);
    return CRC_Get32bitResult(CRC_ENGINE);
}

static void report(uint32_t value) {
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));
    uint8_t text[9];
    for (int i = 0; i < 8; i++) {
        text[i] = "0123456789ABCDEF"[value >> (28 - 4 * i) & 0xF];
    }
    text[8] = '\n';
    USART_WriteBlocking(USART0, text, sizeof text);
}

int main(void) {
    clock_init();
    const gpio_pin_config_t output = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 1);
    GPIO_PinInit(GPIO, 1, 4, &output);
    GPIO_PinInit(GPIO, 1, 6, &output);

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 0, IOCON_FUNC0 | ANALOG);
    IOCON_PinMuxSet(IOCON, 1, 31, IOCON_FUNC7 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 1, 30, IOCON_FUNC7 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 17, IOCON_FUNC9 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 27, IOCON_FUNC9 | IOCON_DIGITAL_EN);
    plu_init();
    comparator_init();
    report(crc());
    while (true) {
        __WFI();
    }
}
