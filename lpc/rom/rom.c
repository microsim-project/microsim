/* A stand-in for the boot ROM of the LPC55S69 of revision 1B: the functions that
 * firmware calls to erase and program the flash.
 *
 * It is not NXP's ROM and has no code of it. It does what UM11126 rev 2.8
 * chapter 9 says, with the types and the addresses of `fsl_iap.c` of NXP's SDK,
 * and drives the flash controller by chapter 5. */

#include <stddef.h>
#include <stdint.h>

#include "rom.h"

#define PAGE 512u
#define WORD 16u
#define WORDS (PAGE / WORD)

/* The controller (UM11126 table 158) and its commands (table 171). */
typedef struct {
    uint32_t cmd;
    uint32_t event;
    uint32_t reserved0[2];
    uint32_t starta;
    uint32_t stopa;
    uint32_t reserved1[26];
    uint32_t dataw[4];
    uint32_t reserved2[978];
    uint32_t int_clr_enable;
    uint32_t int_set_enable;
    uint32_t int_status;
    uint32_t int_enable;
    uint32_t int_clr_status;
} flash_t;
_Static_assert(offsetof(flash_t, dataw) == 0x80, "DATAW0");
_Static_assert(offsetof(flash_t, int_clr_enable) == 0xFD8, "INT_CLR_ENABLE");
#define FLASH ((volatile flash_t *)0x40034000u)

/* FMCCR of SYSCON (table 113). */
#define FMCCR (*(volatile uint32_t *)0x40000400u)
#define PREFEN (1u << 5)

enum { READ_SINGLE_WORD = 3, ERASE_RANGE = 4, BLANK_CHECK = 5, WRITE = 8, PROGRAM = 12 };
enum { FAIL = 1, ERR = 2, DONE = 4, ECC_ERR = 8 };

/* Table 260. */
typedef int32_t status_t;
enum {
    SUCCESS = 0,
    INVALID_ARGUMENT = 4,
    ALIGNMENT_ERROR = 101,
    ADDRESS_ERROR = 102,
    COMMAND_FAILURE = 105,
    UNKNOWN_PROPERTY = 106,
    ERASE_KEY_ERROR = 107,
    ECC_ERROR = 116,
    COMPARE_ERROR = 117,
    BLANK_PAGE = 133,
    SEALED_REGION = 137,
};

/* "lfek", by `fsl_iap.h`. The example of UM11126 section 9.3.2 has 0x6B65666B. */
#define ERASE_KEY 0x6B65666Cu

/* Table 272, and figure 13 with the words of the pages. The flash for programs
 * ends at END. */
#define END 0x9D800u
#define CFPA 0x9DE00u
#define VERSION 0x04u
#define CMPA 0x9E400u
#define KEY_STORE 0x9E600u
#define DIGEST 0x1E0u
/* Section 47.8. */
#define UUID ((const volatile uint8_t *)0x9FC70u)

/* Section 9.3.2. The fields from the mode's on are the caller's. */
typedef struct {
    uint32_t block_base;
    uint32_t total_size;
    uint32_t block_count;
    uint32_t page_size;
    uint32_t sector_size;
    uint32_t ffr_block_base;
    uint32_t ffr_total_size;
    uint32_t ffr_page_size;
    uint32_t cfpa_page_version;
    uint32_t cfpa_page_offset;
} config_t;

/* The prefetch must be off for a command (table 113). `SystemInit` of NXP's SDK
 * turns it on and `fsl_iap.c` leaves it on, so the ROM has to turn it off. The
 * manual does not say that it does. */
static uint32_t command(uint32_t code) {
    const uint32_t fmccr = FMCCR;
    FMCCR = fmccr & ~PREFEN;
    FLASH->int_clr_status = FAIL | ERR | DONE | ECC_ERR;
    FLASH->cmd = code;
    while (!(FLASH->int_status & DONE)) {
    }
    FMCCR = fmccr;
    return FLASH->int_status;
}

/* Whether the pages of a range are those of the flash of `config`. */
static status_t range_check(const config_t *config, uint32_t start, uint32_t length) {
    if (config == NULL) {
        return INVALID_ARGUMENT;
    }
    if ((start | length) % PAGE != 0) {
        return ALIGNMENT_ERROR;
    }
    if (length > config->total_size || start - config->block_base > config->total_size - length) {
        return ADDRESS_ERROR;
    }
    if (length == 0) {
        ((void (*)(void))EMPTY_RANGE)();
    }
    if (start + length > END) {
        ((void (*)(void))PROTECTED_RANGE)();
    }
    return SUCCESS;
}

static status_t flash_init(config_t *config) {
    if (config == NULL) {
        return INVALID_ARGUMENT;
    }
    config->block_base = 0;
    /* `FLASH_Init` of the SDK takes the pages of the protected region off
     * this. */
    config->total_size = 0xA0000;
    config->block_count = 1;
    config->page_size = PAGE;
    /* The manual does not have it. */
    config->sector_size = 0;
    config->ffr_block_base = CFPA;
    config->ffr_total_size = 17 * PAGE;
    config->ffr_page_size = PAGE;
    return SUCCESS;
}

static status_t pages_command(uint32_t code, uint32_t start, uint32_t length) {
    FLASH->starta = start / WORD;
    FLASH->stopa = (start + length - 1) / WORD;
    return command(code) & (FAIL | ERR) ? COMMAND_FAILURE : SUCCESS;
}

static status_t flash_erase(config_t *config, uint32_t start, uint32_t length, uint32_t key) {
    status_t status = range_check(config, start, length);
    if (status == SUCCESS && key != ERASE_KEY) {
        status = ERASE_KEY_ERROR;
    }
    return status == SUCCESS ? pages_command(ERASE_RANGE, start, length) : status;
}

/* The word at `bytes`, which may be anywhere. */
static uint32_t word_load(const uint8_t *bytes) {
    return bytes[0] | bytes[1] << 8 | bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

/* Program whole pages. */
static status_t pages_program(uint32_t start, const uint8_t *source, uint32_t length) {
    for (uint32_t address = start / WORD; address < (start + length) / WORD; address++) {
        FLASH->starta = address;
        for (int n = 0; n < 4; n++, source += 4) {
            FLASH->dataw[n] = word_load(source);
        }
        if (command(WRITE) & (FAIL | ERR)) {
            return COMMAND_FAILURE;
        }
        if (address % WORDS == WORDS - 1 && command(PROGRAM) & (FAIL | ERR)) {
            return COMMAND_FAILURE;
        }
    }
    return SUCCESS;
}

static status_t flash_program(config_t *config, uint32_t start, const uint8_t *source,
                              uint32_t length) {
    const status_t status = range_check(config, start, length);
    if (status != SUCCESS) {
        return status;
    }
    if (source == NULL) {
        return INVALID_ARGUMENT;
    }
    return pages_program(start, source, length);
}

/* Read the word of 16 bytes at `address`. */
static status_t word_read(uint32_t address, uint32_t data[4]) {
    FLASH->starta = address / WORD;
    FLASH->dataw[0] = 0;
    const uint32_t status = command(READ_SINGLE_WORD);
    for (int n = 0; n < 4; n++) {
        data[n] = FLASH->dataw[n];
    }
    if (status & ECC_ERR) {
        return ECC_ERROR;
    }
    return status & (FAIL | ERR) ? COMMAND_FAILURE : SUCCESS;
}

/* Read whole words. */
static status_t words_read(uint32_t start, uint8_t *destination, uint32_t length) {
    for (uint32_t end = start + length; start < end; start += WORD) {
        uint32_t data[4];
        const status_t status = word_read(start, data);
        if (status != SUCCESS) {
            return status;
        }
        for (uint32_t n = 0; n < WORD; n++) {
            *destination++ = data[n / 4] >> (n % 4 * 8);
        }
    }
    return SUCCESS;
}

static status_t flash_read(config_t *config, uint32_t start, uint8_t *destination,
                           uint32_t length) {
    if (config == NULL || destination == NULL) {
        return INVALID_ARGUMENT;
    }
    if ((start | length) % WORD != 0 || length == 0) {
        ((void (*)(void))UNALIGNED_READ)();
    }
    if (length > config->total_size || start - config->block_base > config->total_size - length) {
        return ADDRESS_ERROR;
    }
    return words_read(start, destination, length);
}

static status_t flash_verify_erase(config_t *config, uint32_t start, uint32_t length) {
    const status_t status = range_check(config, start, length);
    if (status != SUCCESS) {
        return status;
    }
    /* "Compare error detected during executing flash_erase_verify". */
    return pages_command(BLANK_CHECK, start, length) == SUCCESS ? SUCCESS : COMPARE_ERROR;
}

static status_t flash_verify_program(config_t *config, uint32_t start, uint32_t length,
                                     const uint8_t *expected, uint32_t *failed_address,
                                     uint32_t *failed_data) {
    status_t status = range_check(config, start, length);
    if (status != SUCCESS) {
        return status;
    }
    if (expected == NULL) {
        return INVALID_ARGUMENT;
    }
    for (uint32_t end = start + length; start < end; start += WORD) {
        uint32_t data[4];
        status = word_read(start, data);
        if (status != SUCCESS) {
            return status;
        }
        for (uint32_t n = 0; n < 4; n++, expected += 4) {
            if (data[n] != word_load(expected)) {
                /* The manual's example has NULL for both. */
                if (failed_address != NULL) {
                    *failed_address = start + 4 * n;
                }
                if (failed_data != NULL) {
                    *failed_data = data[n];
                }
                return COMPARE_ERROR;
            }
        }
    }
    return SUCCESS;
}

/* Table 259. */
static status_t flash_get_property(config_t *config, uint32_t property, uint32_t *value) {
    if (config == NULL || value == NULL) {
        return INVALID_ARGUMENT;
    }
    switch (property) {
    case 0x01:
        *value = config->total_size;
        break;
    case 0x02:
        *value = config->total_size / config->block_count;
        break;
    case 0x03:
        *value = config->block_count;
        break;
    case 0x04:
        *value = config->block_base;
        break;
    case 0x30:
        *value = config->page_size;
        break;
    case 0x41:
        *value = config->ffr_total_size;
        break;
    case 0x42:
        *value = config->ffr_block_base;
        break;
    case 0x43:
        *value = config->ffr_page_size;
        break;
    /* Those of the SDK that the manual does not have. */
    case 0x00:
    case 0x31:
    case 0x40:
        ((void (*)(void))OTHER_PROPERTY)();
        break;
    default:
        return UNKNOWN_PROPERTY;
    }
    return SUCCESS;
}

/* Read `length` bytes at `offset` of the page `page` of the CFPA or CMPA. */
static status_t ffr_page_read(uint32_t page, uint8_t *destination, uint32_t offset,
                              uint32_t length) {
    if ((offset | length) % WORD != 0 || length == 0) {
        ((void (*)(void))UNALIGNED_READ)();
    }
    if (length > PAGE || offset > PAGE - length) {
        ((void (*)(void))PAST_PAGE)();
    }
    const status_t status = words_read(page + offset, destination, length);
    return status == ECC_ERROR ? BLANK_PAGE : status;
}

/* Choose the ping or the pong page: "Page with higher version number is picked as
 * active page by ROM" (section 10.2.2). Of two with the same version it is the
 * pong page, as in `FFR_Init` of `fsl_iap.c`. */
static status_t ffr_init(config_t *config) {
    if (config == NULL) {
        return INVALID_ARGUMENT;
    }
    uint32_t versions[2];
    for (uint32_t n = 0; n < 2; n++) {
        uint32_t words[WORD / 4];
        const status_t status =
            ffr_page_read(CFPA + (1 + n) * PAGE, (uint8_t *)words, 0, sizeof words);
        if (status != SUCCESS) {
            return status;
        }
        versions[n] = words[VERSION / 4];
    }
    const uint32_t newest = versions[0] > versions[1] ? 0 : 1;
    config->cfpa_page_version = versions[newest];
    config->cfpa_page_offset = 1 + newest;
    return SUCCESS;
}

static status_t ffr_get_uuid(config_t *config, uint8_t *uuid) {
    if (config == NULL || uuid == NULL) {
        return INVALID_ARGUMENT;
    }
    for (int n = 0; n < 16; n++) {
        uuid[n] = UUID[n];
    }
    return SUCCESS;
}

static status_t ffr_get_customer_data(config_t *config, uint8_t *data, uint32_t offset,
                                      uint32_t length) {
    if (config == NULL || data == NULL) {
        return INVALID_ARGUMENT;
    }
    return ffr_page_read(CMPA, data, offset, length);
}

static status_t ffr_get_customer_infield_data(config_t *config, uint8_t *data, uint32_t offset,
                                              uint32_t length) {
    if (config == NULL || data == NULL) {
        return INVALID_ARGUMENT;
    }
    if (config->cfpa_page_offset > 2) {
        ((void (*)(void))NO_INFIELD_PAGE)();
    }
    return ffr_page_read(CFPA + config->cfpa_page_offset * PAGE, data, offset, length);
}

/* Whether "the SHA256 value in the page has non-zero value" (`fsl_iap_ffr.h`). An
 * erased page has none. */
static int cmpa_is_sealed(void) {
    uint32_t digest[8];
    if (words_read(CMPA + DIGEST, (uint8_t *)digest, sizeof digest) != SUCCESS) {
        return 0;
    }
    uint32_t bits = 0;
    for (int n = 0; n < 8; n++) {
        bits |= digest[n];
    }
    return bits != 0;
}

/* Erase and program pages of the CMPA. */
static status_t cmpa_write(const config_t *config, uint32_t start, const uint8_t *source,
                           uint32_t length) {
    if (config == NULL || source == NULL) {
        return INVALID_ARGUMENT;
    }
    if (cmpa_is_sealed()) {
        return SEALED_REGION;
    }
    const status_t status = pages_command(ERASE_RANGE, start, length);
    return status == SUCCESS ? pages_program(start, source, length) : status;
}

static status_t ffr_cust_factory_page_write(config_t *config, const uint8_t *data, _Bool seal) {
    if (seal) {
        ((void (*)(void))SEAL)();
    }
    return cmpa_write(config, CMPA, data, PAGE);
}

static status_t ffr_keystore_write(config_t *config, const uint8_t *key_store) {
    return cmpa_write(config, KEY_STORE, key_store, 3 * PAGE);
}

/* The interface of the flash driver, without its version, which the manual does
 * not have: a read of it is a fault. */
__attribute__((section(".driver"), used)) static const void *const driver[] = {
    flash_init,
    flash_erase,
    flash_program,
    flash_verify_erase,
    flash_verify_program,
    flash_get_property,
};
__attribute__((section(".driver_ffr"), used)) static const void *const driver_ffr[] = {
    ffr_init,
    FFR_LOCK_ALL,
    ffr_cust_factory_page_write,
    ffr_get_uuid,
    ffr_get_customer_data,
    ffr_keystore_write,
    FFR_KEYSTORE_GET_AC,
    FFR_KEYSTORE_GET_KC,
    FFR_INFIELD_PAGE_WRITE,
    ffr_get_customer_infield_data,
};
__attribute__((section(".rodata.kb"))) static const void *const kb[] = {
    KB_INIT,
    KB_DEINIT,
    KB_EXECUTE,
};
__attribute__((section(".rodata.skboot"))) static const void *const skboot[] = {
    SKBOOT_AUTHENTICATE,
    SKBOOT_HASHCRYPT_IRQ_HANDLER,
};

/* The tree at 0x130010F0. The driver is the fifth word, as in `fsl_iap.c`, where
 * the example of section 9.3.2.1 has it as the fourth. The words that are left
 * out, such as the copyright, are a fault to read. */
extern const uint32_t driver_start[];
__attribute__((section(".tree_start"), used)) static const void *const tree_start[] = {
    RUN_BOOTLOADER,
    /* The major version of 3, which `fsl_iap.c` asks for. The rest of the
     * version is not in the manual. */
    (void *)0x00030000,
};
__attribute__((section(".tree_driver"), used)) static const void *const tree_driver[] = {
    driver_start,
    kb,
};
__attribute__((section(".tree_skboot"), used)) static const void *const tree_skboot[] = {
    skboot,
};

/* `FLASH_Read` of the SDK calls the address 0x13007539, which is not in the
 * tree. */
__attribute__((section(".read"), naked, used)) static void flash_read_entry(void) {
    __asm__("b.w %c0" : : "i"(flash_read));
}
