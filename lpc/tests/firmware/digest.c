/* Hashes and encrypts with the hash and AES engine and reports over USART0, at
 * 115200 baud on PIO0_30, the first word of each result. The key of the last
 * lines is of the random number generator. */

#include <fsl_hashcrypt.h>
#include <fsl_rng.h>
#include <fsl_usart.h>
#include <string.h>

#include "board.h"

/* The examples of NIST SP 800-38A: the key, the counter and two blocks. */
static const uint8_t key[16] = {0x2B, 0x7E, 0x15, 0x16, 0x28, 0xAE, 0xD2, 0xA6,
                                0xAB, 0xF7, 0x15, 0x88, 0x09, 0xCF, 0x4F, 0x3C};
static const uint8_t first[16] = {0xF0, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7,
                                  0xF8, 0xF9, 0xFA, 0xFB, 0xFC, 0xFD, 0xFE, 0xFF};
static const uint8_t plain[32] = {0x6B, 0xC1, 0xBE, 0xE2, 0x2E, 0x40, 0x9F, 0x96, 0xE9, 0x3D, 0x7E,
                                  0x11, 0x73, 0x93, 0x17, 0x2A, 0xAE, 0x2D, 0x8A, 0x57, 0x1E, 0x03,
                                  0xAC, 0x9C, 0x9E, 0xB7, 0x6F, 0xAC, 0x45, 0xAF, 0x8E, 0x51};

static uint8_t message[1001] __attribute__((aligned(4)));
static volatile bool is_done;

static void report(char name, const uint8_t *result) {
    uint8_t text[10] = {name};
    for (int i = 0; i < 8; i++) {
        text[1 + i] = "0123456789ABCDEF"[result[i / 2] >> (i % 2 ? 0 : 4) & 0xF];
    }
    text[9] = '\n';
    USART_WriteBlocking(USART0, text, sizeof text);
}

static void report_bool(char name, bool value) {
    const uint8_t result[4] = {0, 0, 0, value};
    report(name, result);
}

static void hashed(HASHCRYPT_Type *base, hashcrypt_hash_ctx_t *ctx, status_t status, void *data) {
    (void)base, (void)ctx, (void)data;
    is_done = status == kStatus_Success;
}

static void hash(void) {
    uint8_t digest[32];
    size_t size = 20;
    HASHCRYPT_SHA(HASHCRYPT, kHASHCRYPT_Sha1, (const uint8_t *)"abc", 3, digest, &size);
    report('A', digest);

    /* 1000 times "a", not aligned, and in two parts. */
    memset(message, 'a', sizeof message);
    hashcrypt_hash_ctx_t ctx;
    size = 32;
    HASHCRYPT_SHA_Init(HASHCRYPT, &ctx, kHASHCRYPT_Sha256);
    HASHCRYPT_SHA_Update(HASHCRYPT, &ctx, message + 1, 200);
    HASHCRYPT_SHA_Update(HASHCRYPT, &ctx, message, 800);
    HASHCRYPT_SHA_Finish(HASHCRYPT, &ctx, digest, &size);
    report('B', digest);

    /* The same with the interrupt. */
    HASHCRYPT_SHA_Init(HASHCRYPT, &ctx, kHASHCRYPT_Sha256);
    HASHCRYPT_SHA_SetCallback(HASHCRYPT, &ctx, hashed, NULL);
    HASHCRYPT_SHA_UpdateNonBlocking(HASHCRYPT, &ctx, message, 1000);
    while (!is_done) {
    }
    HASHCRYPT_SHA_Finish(HASHCRYPT, &ctx, digest, &size);
    report('C', digest);
}

static void encrypt(void) {
    hashcrypt_handle_t handle = {.keyType = kHASHCRYPT_UserKey};
    uint8_t out[32], back[32], counter[16];
    HASHCRYPT_AES_SetKey(HASHCRYPT, &handle, key, sizeof key);
    HASHCRYPT_AES_EncryptEcb(HASHCRYPT, &handle, plain, out, sizeof plain);
    report('D', out + 16);
    memcpy(counter, first, sizeof counter);
    HASHCRYPT_AES_CryptCtr(HASHCRYPT, &handle, plain, out, 20, counter, NULL, NULL);
    report('E', out + 16);

    uint32_t random[2][8];
    RNG_Init(RNG);
    RNG_GetRandomData(RNG, random, sizeof random);
    report_bool('F', memcmp(random[0], random[1], sizeof random[0]) != 0);
    HASHCRYPT_AES_SetKey(HASHCRYPT, &handle, (const uint8_t *)random[0], sizeof random[0]);
    HASHCRYPT_AES_EncryptCbc(HASHCRYPT, &handle, plain, out, sizeof plain, first);
    HASHCRYPT_AES_DecryptCbc(HASHCRYPT, &handle, out, back, sizeof plain, first);
    report_bool('G', memcmp(plain, out, sizeof plain) != 0);
    report('H', back + 16);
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

    HASHCRYPT_Init(HASHCRYPT);
    hash();
    encrypt();
    while (true) {
        __WFI();
    }
}
