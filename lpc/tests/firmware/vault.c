/* Enrolls the PUF, wraps keys with it and has them back after it was off, one of
 * them as a hidden key for AES. Reports the first word of each result. */

#include <fsl_clock.h>
#include <fsl_hashcrypt.h>
#include <fsl_puf.h>
#include <string.h>

#include "report.h"

#define KEY_CODE_SIZE PUF_GET_KEY_CODE_SIZE_FOR_KEY_SIZE(16)

/* The key, the plain text of NIST SP 800-38A. */
static const uint8_t key[16] = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
                                0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};
static const uint8_t plain[16] = {0x6B, 0xC1, 0xBE, 0xE2, 0x2E, 0x40, 0x9F, 0x96,
                                  0xE9, 0x3D, 0x7E, 0x11, 0x73, 0x93, 0x17, 0x2A};

static uint8_t activation[PUF_ACTIVATION_CODE_SIZE] __attribute__((aligned(4)));
static uint8_t hidden[KEY_CODE_SIZE] __attribute__((aligned(4)));
static uint8_t user[KEY_CODE_SIZE] __attribute__((aligned(4)));
static uint8_t own[KEY_CODE_SIZE] __attribute__((aligned(4)));

static void check(char name, status_t status) { report_bool(name, status == kStatus_Success); }

int main(void) {
    /* At 12 MHz, as the program waits for most of its time. */
    CLOCK_SetupFROClocking(12000000);
    CLOCK_AttachClk(kFRO12M_to_MAIN_CLK);
    report_init();

    puf_config_t config;
    PUF_GetDefaultConfig(&config);
    check('A', PUF_Init(PUF, &config));
    check('B', PUF_Enroll(PUF, activation, sizeof activation));
    check('C', PUF_SetUserKey(PUF, kPUF_KeyIndex_00, key, sizeof key, hidden, sizeof hidden));
    check('D', PUF_SetUserKey(PUF, kPUF_KeyIndex_01, key, sizeof key, user, sizeof user));
    check('E', PUF_SetIntrinsicKey(PUF, kPUF_KeyIndex_02, sizeof key, own, sizeof own));
    PUF_Deinit(PUF, &config);

    /* The driver waits for as long as it takes until the PUF starts anew. */
    PUF_GetDefaultConfig(&config);
    check('F', PUF_Init(PUF, &config));
    check('G', PUF_Start(PUF, activation, sizeof activation));
    uint32_t out[3][4];
    check('H', PUF_GetKey(PUF, user, sizeof user, (uint8_t *)out[0], sizeof out[0]));
    report_bool('I', memcmp(out[0], key, sizeof key) == 0);
    check('J', PUF_GetKey(PUF, own, sizeof own, (uint8_t *)out[1], sizeof out[1]));
    check('K', PUF_GetKey(PUF, own, sizeof own, (uint8_t *)out[2], sizeof out[2]));
    report_bool('L', memcmp(out[1], out[2], sizeof out[1]) == 0);

    check('M', PUF_GetHwKey(PUF, hidden, sizeof hidden, kPUF_KeySlot0, 0x5EC12E7));
    HASHCRYPT_Init(HASHCRYPT);
    hashcrypt_handle_t handle = {.keyType = kHASHCRYPT_SecretKey};
    HASHCRYPT_AES_SetKey(HASHCRYPT, &handle, NULL, sizeof key);
    check('N', HASHCRYPT_AES_EncryptEcb(HASHCRYPT, &handle, plain, (uint8_t *)out[0], 16));
    report('O', (const uint8_t *)out[0]);
    while (true) {
        __WFI();
    }
}
