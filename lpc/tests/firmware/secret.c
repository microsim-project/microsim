/* Has PRINCE encrypt 8 kB of the flash with a key and an IV of the PUF, and
 * reads them. */

#include <fsl_clock.h>
#include <fsl_iap.h>
#include <fsl_iap_ffr.h>
#include <fsl_prince.h>
#include <fsl_puf.h>
#include <string.h>

#include "report.h"

/* A sub-region of the second region. */
#define START 0x48000
#define SIZE 0x2000

static uint32_t activation[PUF_ACTIVATION_CODE_SIZE / 4];
static uint32_t key_code[PUF_GET_KEY_CODE_SIZE_FOR_KEY_SIZE(16) / 4];
static uint8_t data[SIZE] __attribute__((aligned(4)));
static flash_config_t flash;

static void check(char name, bool is_right) { report_bool(name, is_right); }

int main(void) {
    /* At 12 MHz, as the program waits for most of its time. */
    CLOCK_SetupFROClocking(12000000);
    CLOCK_AttachClk(kFRO12M_to_MAIN_CLK);
    report_init();
    check('A', FLASH_Init(&flash) == kStatus_FLASH_Success);
    check('B', FFR_Init(&flash) == kStatus_FLASH_Success);

    puf_config_t config;
    PUF_GetDefaultConfig(&config);
    PUF_Init(PUF, &config);
    PUF_Enroll(PUF, (uint8_t *)activation, sizeof activation);
    PUF_SetIntrinsicKey(PUF, kPUF_KeyIndex_00, 16, (uint8_t *)key_code, sizeof key_code);
    PUF_Deinit(PUF, &config);
    PUF_GetDefaultConfig(&config);
    PUF_Init(PUF, &config);
    check('C', PUF_Start(PUF, (uint8_t *)activation, sizeof activation) == kStatus_Success);
    /* The slots are those of the key management, the first of which is the AES
     * engine's. */
    check('D', PUF_GetHwKey(PUF, (uint8_t *)key_code, sizeof key_code, kPUF_KeySlot2, 0x3A5C) ==
                   kStatus_Success);

    /* The IV stays in RAM. Of the function of the boot ROM that would store it, the
     * manual says too little for a model. */
    uint8_t iv_code[FLASH_FFR_IV_CODE_SIZE] __attribute__((aligned(4)));
    PRINCE_GenNewIV(kPRINCE_Region1, iv_code, false, &flash);
    check('E', PRINCE_LoadIV(kPRINCE_Region1, iv_code) == kStatus_Success);
    check('F', FLASH_Erase(&flash, START, SIZE, kFLASH_ApiEraseKey) == kStatus_FLASH_Success);
    check('G', PRINCE_SetEncryptForAddressRange(kPRINCE_Region1, START, SIZE, &flash, false) ==
                   kStatus_Success);
    for (uint32_t i = 0; i < SIZE; i++) {
        data[i] = i * 7 + i / 256;
    }
    PRINCE_EncryptEnable(PRINCE);
    check('H', PRINCE_FlashProgramWithChecker(&flash, START, data, SIZE) == kStatus_FLASH_Success);
    PRINCE_EncryptDisable(PRINCE);
    check('I', memcmp((const void *)START, data, SIZE) == 0);
    while (true) {
        __WFI();
    }
}
