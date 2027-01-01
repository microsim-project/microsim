/* Reports of a program over USART0, at 115200 baud on PIO0_30. */

#include <fsl_clock.h>
#include <fsl_iocon.h>
#include <fsl_usart.h>

static inline void report_init(void) {
    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));
}

/* A line with `name` and the first word of `result`. */
static inline void report(char name, const uint8_t *result) {
    uint8_t text[10] = {name};
    for (int i = 0; i < 8; i++) {
        text[1 + i] = "0123456789ABCDEF"[result[i / 2] >> (i % 2 ? 0 : 4) & 0xF];
    }
    text[9] = '\n';
    USART_WriteBlocking(USART0, text, sizeof text);
}

static inline void report_bool(char name, bool value) {
    const uint8_t result[4] = {0, 0, 0, value};
    report(name, result);
}
