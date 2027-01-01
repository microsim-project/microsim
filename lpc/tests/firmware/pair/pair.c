/* CPU0 copies the program of CPU1 to the RAM and starts it. Then it sends it the
 * numbers from 1 to 5 through the mailbox, and writes what comes back over
 * USART0, at 115200 baud on PIO0_30. CPU1 answers with their squares. Once it
 * has them all, CPU0 stops CPU1 and raises PIO1_7. */

#include <fsl_mailbox.h>
#include <fsl_usart.h>

#include "board.h"

#define NUMBERS 5
/* Where CPU1's program is linked to run from. */
#define CPU1_RAM 0x20033000u

extern const uint32_t cpu1_image[], cpu1_image_end[];

static volatile uint32_t answer;

void MAILBOX_IRQHandler(void) {
    answer = MAILBOX_GetValue(MAILBOX, kMAILBOX_CM33_Core0);
    MAILBOX_ClearValueBits(MAILBOX, kMAILBOX_CM33_Core0, answer);
}

/* As mcmgr_start_core_internal of NXP's multicore manager does. */
static void cpu1_start(void) {
    SYSCON->CPUCFG |= SYSCON_CPUCFG_CPU1ENABLE_MASK;
    SYSCON->CPBOOT = SYSCON_CPBOOT_CPBOOT(CPU1_RAM);
    const uint32_t control = SYSCON->CPUCTRL | 0xc0c48000U;
    SYSCON->CPUCTRL = control | SYSCON_CPUCTRL_CPU1RSTEN_MASK | SYSCON_CPUCTRL_CPU1CLKEN_MASK;
    SYSCON->CPUCTRL = (control | SYSCON_CPUCTRL_CPU1CLKEN_MASK) & (~SYSCON_CPUCTRL_CPU1RSTEN_MASK);
}

/* As mcmgr_stop_core_internal does. */
static void cpu1_stop(void) {
    const uint32_t control = SYSCON->CPUCTRL | 0xc0c48000U;
    SYSCON->CPUCTRL = (control | SYSCON_CPUCTRL_CPU1RSTEN_MASK) & (~SYSCON_CPUCTRL_CPU1CLKEN_MASK);
}

static void number_write(uint32_t number) {
    uint8_t text[4], *first = text + sizeof text;
    *--first = ' ';
    do {
        *--first = '0' + number % 10;
        number /= 10;
    } while (number != 0);
    USART_WriteBlocking(USART0, first, text + sizeof text - first);
}

int main(void) {
    clock_init();
    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    const gpio_pin_config_t low = {kGPIO_DigitalOutput, 0};
    GPIO_PortInit(GPIO, 1);
    GPIO_PinInit(GPIO, 1, 6, &low);
    GPIO_PinInit(GPIO, 1, 7, &low);

    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.baudRate_Bps = 115200;
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));

    MAILBOX_Init(MAILBOX);
    EnableIRQ(MAILBOX_IRQn);
    for (uint32_t word = 0; word < (uint32_t)(cpu1_image_end - cpu1_image); word++) {
        ((uint32_t *)CPU1_RAM)[word] = cpu1_image[word];
    }
    cpu1_start();

    for (uint32_t number = 1; number <= NUMBERS; number++) {
        answer = 0;
        MAILBOX_SetValue(MAILBOX, kMAILBOX_CM33_Core1, number);
        while (answer == 0) {
        }
        number_write(answer);
    }
    /* Let CPU1 blink a little. */
    SDK_DelayAtLeastUs(10000, CORE_HZ);
    cpu1_stop();
    GPIO_PinWrite(GPIO, 1, 7, 1);
    while (true) {
        __WFI();
    }
}
