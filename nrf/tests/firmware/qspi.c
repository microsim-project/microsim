/* The flash of the XIAO nRF52840, a P25Q16H, with the QSPI's driver: its ID, an
 * erase, a write, a read, and a function that runs from it. UARTE0 prints what
 * comes of each. */

#include <string.h>

#include <nrfx_qspi.h>

#include "print.h"

/* The sector that the program uses, and where the CPU sees it. */
#define SECTOR 0x1000
#define XIP 0x12000000

static volatile bool done;

static void qspi_event(nrfx_qspi_evt_t event, void *context) {
    (void)event;
    (void)context;
    done = true;
}

static void done_wait(void) {
    while (!done) {
        __WFE();
    }
    done = false;
}

/* The function that is copied to the flash, and runs from there. */
__attribute__((noinline)) static uint32_t triangle(uint32_t n) {
    uint32_t sum = 0;
    for (; n != 0; n--) {
        sum += n;
        __asm__ volatile("");
    }
    return sum;
}

/* Send a custom instruction of `length` bytes with IO2 and IO3 high, as they
 * are WP# and HOLD# until QE is set. */
static void instruct(uint8_t opcode, void const *data, uint8_t length, bool writes, void *answer) {
    nrf_qspi_cinstr_conf_t instruction =
        NRFX_QSPI_DEFAULT_CINSTR(opcode, (nrf_qspi_cinstr_len_t)length);
    instruction.io2_level = instruction.io3_level = true;
    instruction.wipwait = instruction.wren = writes;
    CHECK(nrfx_qspi_cinstr_xfer(&instruction, data, answer));
}

static void busy_wait(void) {
    while (nrfx_qspi_mem_busy_check() != 0) {
    }
}

static char line[32];

int main(void) {
    print_init();

    nrfx_qspi_config_t config =
        NRFX_QSPI_DEFAULT_CONFIG(NRF_GPIO_PIN_MAP(0, 21), NRF_GPIO_PIN_MAP(0, 25),
                                 NRF_GPIO_PIN_MAP(0, 20), NRF_GPIO_PIN_MAP(0, 24),
                                 NRF_GPIO_PIN_MAP(0, 22), NRF_GPIO_PIN_MAP(0, 23));
    config.prot_if.readoc = NRF_QSPI_READOC_READ4IO;
    config.prot_if.writeoc = NRF_QSPI_WRITEOC_PP4O;
    config.phy_if.sck_freq = NRF_QSPI_FREQ_DIV1;
    /* 8 us between instructions, as after reset, for fewer polls in the test. */
    config.phy_if.sck_delay = 0x80;
    config.xip_offset = SECTOR;
    CHECK(nrfx_qspi_init(&config, qspi_event, NULL));

    uint8_t id[3] = {0};
    instruct(0x9F, id, 4, false, id);
    char *end = hex(line, id, sizeof(id));
    memcpy(end, "\r\n", 2);
    print(line, end + 2);

    /* QE, for the instructions on four lines. */
    static uint8_t const status[2] = {0, 2};
    instruct(0x01, status, 3, true, NULL);

    static uint8_t block[512] __ALIGNED(4), copy[512] __ALIGNED(4);
    for (unsigned n = 0; n < sizeof(block); n++) {
        block[n] = (uint8_t)(n * 7);
    }
    memcpy(block, (void const *)((uint32_t)triangle & ~1u), 64);
    CHECK(nrfx_qspi_erase(NRF_QSPI_ERASE_LEN_4KB, SECTOR));
    done_wait();
    CHECK(nrfx_qspi_write(block, sizeof(block), SECTOR));
    done_wait();
    CHECK(nrfx_qspi_read(copy, sizeof(copy), SECTOR));
    done_wait();
    memcpy(line, memcmp(block, copy, sizeof(copy)) == 0 ? "same\r\n" : "else\r\n", 6);
    print(line, line + 6);

    uint32_t (*there)(uint32_t) = (uint32_t(*)(uint32_t))(XIP | 1);
    end = decimal(line, there(100));
    memcpy(end, "\r\n", 2);
    print(line, end + 2);

    /* The driver's workaround for erratum 215 comes before this one. */
    CHECK(nrfx_qspi_erase(NRF_QSPI_ERASE_LEN_4KB, SECTOR));
    done_wait();
    busy_wait();
    CHECK(nrfx_qspi_read(copy, 4, SECTOR));
    done_wait();
    end = hex(line, copy, 4);
    memcpy(end, "\r\n", 2);
    print(line, end + 2);
    nrfx_qspi_uninit();
    while (true) {
        __WFE();
    }
}
