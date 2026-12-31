/* Counts its starts in a page of the flash, with the functions of the boot ROM,
 * and reports how many were before, with the last byte of its UUID, over USART0, at 115200 baud on PIO0_30. */

#include <fsl_iap.h>
#include <fsl_iap_ffr.h>
#include <fsl_usart.h>
#include <string.h>

#include "board.h"

#define RECORD 0x40000u
#define PAGE 512u
#define MAGIC 0x54524154u

static flash_config_t flash;
static uint32_t page[PAGE / sizeof(uint32_t)];

static void report(char kind, uint32_t value) {
    uint8_t text[] = {kind, '0' + value / 100 % 10, '0' + value / 10 % 10, '0' + value % 10, '\n'};
    USART_WriteBlocking(USART0, text, sizeof text);
}

static void check(status_t status) {
    if (status != kStatus_Success) {
        report('E', status);
        while (true) {
            __WFI();
        }
    }
}

int main(void) {
    clock_init();
    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));

    uint32_t size = 0;
    check(FLASH_Init(&flash));
    check(FLASH_GetProperty(&flash, kFLASH_PropertyPflashTotalSize, &size));
    report('K', size / 1024);
    uint8_t uuid[16];
    check(FFR_Init(&flash));
    check(FFR_GetUUID(&flash, uuid));
    report('U', uuid[15]);

    /* A read of an erased page would be a hard fault, but for the ROM's. */
    const status_t status = FLASH_Read(&flash, RECORD, (uint8_t *)page, PAGE);
    if (status != kStatus_FLASH_EccError) {
        check(status);
    }
    const uint32_t starts = status == kStatus_Success && page[0] == MAGIC ? page[1] : 0;
    report('N', starts);

    page[0] = MAGIC;
    page[1] = starts + 1;
    check(FLASH_Erase(&flash, RECORD, PAGE, kFLASH_ApiEraseKey));
    check(FLASH_VerifyErase(&flash, RECORD, PAGE));
    check(FLASH_Program(&flash, RECORD, (const uint8_t *)page, PAGE));
    check(FLASH_VerifyProgram(&flash, RECORD, PAGE, (const uint8_t *)page, NULL, NULL));
    check(memcmp((const void *)RECORD, page, PAGE) == 0 ? kStatus_Success : kStatus_Fail);
    report('D', 0);
    while (true) {
        __WFI();
    }
}
