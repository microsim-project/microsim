/* A stand-in for the boot ROM of the LPC55S69 of revision 1B: the functions that
 * firmware calls to erase and program the flash and to go into a low-power mode,
 * and what sets TrustZone up before the program starts.
 *
 * It is not NXP's ROM and has no code of it. It does what UM11126 rev 2.8
 * chapter 9 says, with the types and the addresses of `fsl_iap.c` of NXP's SDK,
 * and drives the flash controller by chapter 5. For the low-power modes it does
 * what chapter 14 says, as `fsl_power.c` calls it. */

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
    OUT_OF_DATE_PAGE = 132,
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

/* "The length must equal the page size" (table 269). "Application code uses API
 * to update the scratch page" (section 10.2.2), and the next start takes it if it
 * has a higher version. */
static status_t ffr_infield_page_write(config_t *config, const uint8_t *data, uint32_t length) {
    if (data == NULL || length != PAGE) {
        return INVALID_ARGUMENT;
    }
    config_t active;
    status_t status = config == NULL ? INVALID_ARGUMENT : ffr_init(&active);
    if (status != SUCCESS) {
        return status;
    }
    if (word_load(data + VERSION) <= active.cfpa_page_version) {
        return OUT_OF_DATE_PAGE;
    }
    status = pages_command(ERASE_RANGE, CFPA, PAGE);
    return status == SUCCESS ? pages_program(CFPA, data, PAGE) : status;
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
    ffr_infield_page_write,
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

/* `LPC_LOWPOWER_T` of `fsl_power.c`, whose WAKEUPINT is the ninth and tenth
 * word of 15. */
typedef struct {
    uint32_t words[15];
} low_power_t;
#define WAKEUPINT 8
#define NVIC_ISER ((volatile uint32_t *)0xE000E100u)
#define NVIC_ICER ((volatile uint32_t *)0xE000E180u)
#define SCR (*(volatile uint32_t *)0xE000ED10u)
#define SLEEPDEEP (1u << 2)

/* "CPU0 interrupt enable registers (NVIC->ISER) are modified" (section 14.4).
 * The interrupt that wakes the chip is taken once the caller allows it. */
static void set_lowpower_mode(const low_power_t *config) {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\n cpsid i" : "=r"(primask) : : "memory");
    for (int n = 0; n < 2; n++) {
        NVIC_ICER[n] = 0xFFFFFFFFu;
        NVIC_ISER[n] = config->words[WAKEUPINT + n];
    }
    for (int n = 0; n < 15; n++) {
        LOW_POWER[n] = config->words[n];
    }
    SCR |= SLEEPDEEP;
    __asm__ volatile("dsb\n wfi\n isb" : : : "memory");
    SCR &= ~SLEEPDEEP;
    LOW_POWER[15] = 0;
    __asm__ volatile("msr primask, %0" : : "r"(primask) : "memory");
}

/* `lowpower_driver_interface_t`. */
__attribute__((section(".power"), used)) static const void *const power[] = {
    POWER_CYCLE_CPU_AND_FLASH,
    set_lowpower_mode,
};

/* The TrustZone preset, the last words of an image (UM11126 section 7.5.3.2):
 * the offset of a word in `tzm_secure_config_t`, and the register that it goes
 * to. Those of the structure's words that are not here are in `preset`, or have
 * no register in the manual, and `../src/boot.rs` checks them. */
typedef struct {
    volatile uint32_t *to;
    uint32_t from;
} preset_t;
/* A word that is not in the structure. */
#define VALUE(value) (0x80000000u | (value))
#define WORD_TO(to, from) {(volatile uint32_t *)(to), (from)}
#define WORDS_2(to, from) WORD_TO(to, from), WORD_TO((to) + 4u, (from) + 4u)
#define WORDS_3(to, from) WORDS_2(to, from), WORD_TO((to) + 8u, (from) + 8u)
#define WORDS_4(to, from) WORDS_2(to, from), WORDS_2((to) + 8u, (from) + 8u)
#define WORDS_8(to, from) WORDS_4(to, from), WORDS_4((to) + 16u, (from) + 16u)
/* MPU_RNR, and RBAR and RLAR of four regions from it on. */
#define MPU(base, from)                                                                            \
    WORDS_2((base) + 0xDC0u, (from)), WORD_TO((base) + 0xD98u, VALUE(0)),                          \
        WORDS_8((base) + 0xD9Cu, (from) + 0x08u), WORD_TO((base) + 0xD98u, VALUE(4)),              \
        WORDS_8((base) + 0xD9Cu, (from) + 0x28u)
/* SAU_RNR, SAU_RBAR and SAU_RLAR. */
#define SAU(n) WORD_TO(0xE000EDD8u, VALUE(n)), WORDS_2(0xE000EDDCu, 0xB0u + 8u * (n))
/* The secure AHB controller. */
#define AHB(offset) (0x500AC000u + (offset))

__attribute__((used)) static const preset_t preset_words[] = {
    WORD_TO(0xE000ED08u, 0x00u),  /* VTOR */
    WORD_TO(0xE002ED08u, 0x04u),  /* VTOR_NS */
    WORDS_2(0xE000E380u, 0x08u),  /* NVIC_ITNS0 and 1 */
    WORD_TO(0x50000804u, 0x10u),  /* CPBOOT */
    MPU(0xE000E000u, 0x18u),      /* its own, without MPU_CTRL */
    WORD_TO(0xE002ED94u, 0x60u),  /* MPU_CTRL_NS */
    MPU(0xE002E000u, 0x64u),
    SAU(0), SAU(1), SAU(2), SAU(3), SAU(4), SAU(5), SAU(6), SAU(7),
    WORD_TO(AHB(0x000u), 0x0F0u), /* FLASH_ROM_SLAVE_RULE */
    WORDS_3(AHB(0x010u), 0x0F4u), /* FLASH_MEM_RULE */
    WORDS_4(AHB(0x020u), 0x100u), /* ROM_MEM_RULE */
    WORD_TO(AHB(0x030u), 0x110u), /* RAMX */
    WORD_TO(AHB(0x040u), 0x114u),
    WORD_TO(AHB(0x050u), 0x118u), /* RAM0 */
    WORDS_2(AHB(0x060u), 0x11Cu),
    WORD_TO(AHB(0x070u), 0x124u), /* RAM1 */
    WORDS_2(AHB(0x080u), 0x128u),
    WORD_TO(AHB(0x090u), 0x130u), /* RAM2 */
    WORDS_2(AHB(0x0A0u), 0x134u),
    WORD_TO(AHB(0x0B0u), 0x13Cu), /* RAM3 */
    WORDS_2(AHB(0x0C0u), 0x140u),
    WORD_TO(AHB(0x0D0u), 0x148u), /* RAM4 */
    WORD_TO(AHB(0x0E0u), 0x14Cu),
    WORD_TO(AHB(0x0F0u), 0x150u), /* APB_BRIDGE_SLAVE_RULE */
    WORDS_3(AHB(0x100u), 0x154u), /* APB_BRIDGE0_MEM_CTRL */
    WORDS_4(AHB(0x110u), 0x164u), /* APB_BRIDGE1_MEM_CTRL */
    WORDS_2(AHB(0x120u), 0x174u), /* AHB_LAYER8_SLAVE0_RULE and 1 */
    WORDS_2(AHB(0x130u), 0x17Cu), /* AHB_LAYER9_SLAVE0_RULE and 1 */
    WORDS_2(AHB(0x140u), 0x184u), /* AHB_LAYER10_SLAVE0_RULE and 1 */
    WORD_TO(AHB(0x150u), 0x18Cu), /* AHB_SEC_CTRL_MEM_RULE */
    WORD_TO(AHB(0x160u), 0x190u), /* USB_HS_SLAVE_RULE */
    WORD_TO(AHB(0x170u), 0x194u), /* USB_HS_MEM_RULE */
    WORDS_2(AHB(0xF80u), 0x198u), /* SEC_GPIO_MASK0 and 1 */
    WORDS_2(AHB(0xF90u), 0x1A8u), /* SEC_CPU_INT_MASK0 and 1 */
    WORD_TO(AHB(0xFBCu), 0x1B0u), /* SEC_MASK_LOCK */
    WORDS_2(AHB(0xFD0u), 0x1B4u), /* MASTER_SEC_LEVEL and its inverse */
    WORDS_2(AHB(0xFECu), 0x1BCu), /* CPU0_LOCK_REG and CPU1_LOCK_REG */
};
_Static_assert(sizeof(preset_t) == 8, "a word and where it goes");

/* Copy the preset and start the image. What turns the checks on comes last, when
 * nothing of the image is left to read but its first instruction. It uses no
 * RAM, which a program may keep something in through a reset. */
__attribute__((naked, used)) static void preset(void) {
    __asm__(
        "ldr r4, =0x10000000\n"
        "ldr r0, [r4, #0x20]\n" /* the image's length */
        "add r0, r0, r4\n"
        "sub r0, r0, #0x1D0\n" /* sizeof(tzm_secure_config_t) */
        "ldr r1, =preset_words\n"
        "ldr r2, =preset_words + %c0\n"
        "0: ldrd r3, r5, [r1], #8\n"
        "cmp r5, #0\n"
        "ite lt\n"
        "uxthlt r5, r5\n"
        "ldrge r5, [r0, r5]\n"
        "str r5, [r3]\n"
        "cmp r1, r2\n"
        "bne 0b\n"
        "ldr r1, =0xE000ED00\n"
        "ldr r2, [r0, #0x1CC]\n" /* SECUREFAULTENA of misc_tzm_settings */
        "lsls r2, r2, #19\n"
        "str r2, [r1, #0x24]\n" /* SHCSR */
        "ldr r2, [r0, #0x14]\n"
        "ldr r3, [r0, #0xAC]\n"
        "ldr r5, [r0, #0x1C4]\n"
        "ldr r6, [r0, #0x1C8]\n"
        "ldrd r7, r12, [r4]\n"
        "ldr r0, =0x500ACFF8\n"
        "str r3, [r1, #0xD0]\n"  /* SAU_CTRL */
        "strd r5, r6, [r0]\n"    /* MISC_CTRL_DP_REG and MISC_CTRL_REG */
        "str r2, [r1, #0x94]\n"  /* MPU_CTRL */
        "dsb\n"
        "isb\n"
        "msr msp, r7\n"
        "bx r12\n"
        ".ltorg\n"
        : : "i"(sizeof(preset_words)));
}

/* The vector table with which `../src/boot.rs` starts it. The stack is not used:
 * it is that of the RAM that NXP's ROM keeps for itself (section 7.4.1). */
__attribute__((section(".preset"), used)) static const void *const preset_table[] = {
    (void *)0x30004000,
    preset,
};
