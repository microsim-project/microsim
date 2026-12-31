/* The program writes to a W25Q16JV on the high-speed SPI, reads it back by
 * interrupts, and reports what it read over USART0, at 115200 baud on PIO0_30. */

#include <fsl_spi.h>
#include <fsl_usart.h>

#include "board.h"

#define SPI_HZ 24000000

static spi_master_handle_t handle;
static volatile bool done;

static void transfer_done(SPI_Type *spi, spi_master_handle_t *handle, status_t status,
                          void *data) {
    (void)spi, (void)handle, (void)data;
    done = status == kStatus_SPI_Idle;
}

/* Send a command of `length` bytes. The flash stays selected unless it `ends`
 * there. */
static void command(const uint8_t *bytes, size_t length, bool ends) {
    spi_transfer_t transfer = {
        .txData = bytes,
        .dataSize = length,
        .configFlags = ends ? kSPI_FrameAssert : 0,
    };
    SPI_MasterTransferBlocking(SPI8, &transfer);
}

/* Read what comes after a command, by interrupts. */
static void data_read(uint8_t *bytes, size_t length) {
    spi_transfer_t transfer = {
        .rxData = bytes,
        .dataSize = length,
        .configFlags = kSPI_FrameAssert,
    };
    done = false;
    SPI_MasterTransferNonBlocking(SPI8, &handle, &transfer);
    while (!done) {
    }
}

static void usart_init(void) {
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));
}

static void spi_init(void) {
    CLOCK_SetClkDiv(kCLOCK_DivFrohfClk, 2, false);
    CLOCK_AttachClk(kFRO_HF_DIV_to_HSLSPI);
    spi_master_config_t config;
    SPI_MasterGetDefaultConfig(&config);
    config.sselNum = kSPI_Ssel1;
    config.baudRate_Bps = SPI_HZ;
    SPI_MasterInit(SPI8, &config, CLOCK_GetHsLspiClkFreq());
    SPI_MasterTransferCreateHandle(SPI8, &handle, transfer_done, NULL);
}

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 26, IOCON_FUNC9 | IOCON_DIGITAL_EN | IOCON_SLEW_FAST);
    IOCON_PinMuxSet(IOCON, 1, 1, IOCON_FUNC5 | IOCON_DIGITAL_EN | IOCON_SLEW_FAST);
    IOCON_PinMuxSet(IOCON, 1, 2, IOCON_FUNC6 | IOCON_DIGITAL_EN | IOCON_SLEW_FAST);
    /* The flash leaves its output alone while it takes a command. */
    IOCON_PinMuxSet(IOCON, 1, 3, IOCON_FUNC6 | IOCON_DIGITAL_EN | IOCON_MODE_PULLUP);
    usart_init();
    spi_init();

    uint8_t id[3];
    command((const uint8_t[]){0x9F}, 1, false);
    data_read(id, sizeof id);

    /* Write Enable, Page Program at 0x1000, and Read Status Register-1 until
     * the flash is not busy. */
    command((const uint8_t[]){0x06}, 1, true);
    command((const uint8_t[]){0x02, 0x00, 0x10, 0x00}, 4, false);
    command((const uint8_t *)" is the flash\r\n", 15, true);
    uint8_t status;
    do {
        command((const uint8_t[]){0x05}, 1, false);
        data_read(&status, 1);
    } while (status & 1);

    uint8_t text[15];
    command((const uint8_t[]){0x03, 0x00, 0x10, 0x00}, 4, false);
    data_read(text, sizeof text);

    for (size_t n = 0; n < sizeof id; n++) {
        static const char digits[] = "0123456789ABCDEF";
        const uint8_t hex[] = {digits[id[n] >> 4], digits[id[n] & 0xF]};
        USART_WriteBlocking(USART0, hex, sizeof hex);
    }
    USART_WriteBlocking(USART0, text, sizeof text);
    while (true) {
        __WFI();
    }
}
