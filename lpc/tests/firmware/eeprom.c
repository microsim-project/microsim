/* The program writes to a 24LC256 on Flexcomm 1, at 400 kHz on the I2C pins
 * PIO0_13 and PIO0_14, reads it back by interrupts, and reports what it read
 * over USART0, at 115200 baud on PIO0_30. */

#include <fsl_i2c.h>
#include <fsl_usart.h>

#include "board.h"

#define ADDRESS 0x50
/* Across the end of a page of 64 bytes, which two writes make up for. */
#define PLACE 0x1238
#define FIRST 8

static i2c_master_handle_t handle;
static volatile status_t result = kStatus_I2C_Busy;

static void transfer_done(I2C_Type *i2c, i2c_master_handle_t *handle, status_t status,
                          void *data) {
    (void)i2c, (void)handle, (void)data;
    result = status;
}

static i2c_master_transfer_t transfer(i2c_direction_t direction, uint16_t place, void *data,
                                      size_t size) {
    return (i2c_master_transfer_t){
        .flags = kI2C_TransferDefaultFlag,
        .slaveAddress = ADDRESS,
        .direction = direction,
        .subaddress = place,
        .subaddressSize = 2,
        .data = data,
        .dataSize = size,
    };
}

/* Write to the EEPROM once it acknowledges, as it does not during a write. How
 * often it did not. */
static unsigned write(uint16_t place, void *data, size_t size) {
    i2c_master_transfer_t write = transfer(kI2C_Write, place, data, size);
    unsigned refusals = 0;
    while (I2C_MasterTransferBlocking(I2C1, &write) != kStatus_Success) {
        refusals++;
    }
    return refusals;
}

static status_t read(uint16_t place, void *data, size_t size) {
    i2c_master_transfer_t read = transfer(kI2C_Read, place, data, size);
    result = kStatus_I2C_Busy;
    I2C_MasterTransferNonBlocking(I2C1, &handle, &read);
    while (result == kStatus_I2C_Busy) {
    }
    return result;
}

static void usart_init(void) {
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM0);
    usart_config_t config;
    USART_GetDefaultConfig(&config);
    config.enableTx = true;
    USART_Init(USART0, &config, CLOCK_GetFlexCommClkFreq(0));
}

static void i2c_init(void) {
    CLOCK_AttachClk(kFRO12M_to_FLEXCOMM1);
    i2c_master_config_t config;
    I2C_MasterGetDefaultConfig(&config);
    config.baudRate_Bps = 400000;
    I2C_MasterInit(I2C1, &config, CLOCK_GetFlexCommClkFreq(1));
    I2C_MasterTransferCreateHandle(I2C1, &handle, transfer_done, NULL);
}

int main(void) {
    clock_init();

    CLOCK_EnableClock(kCLOCK_Iocon);
    IOCON_PinMuxSet(IOCON, 0, 30, IOCON_FUNC1 | IOCON_DIGITAL_EN);
    /* In I2C mode, which is a 0 in EGP. */
    IOCON_PinMuxSet(IOCON, 0, 13, IOCON_FUNC5 | IOCON_DIGITAL_EN);
    IOCON_PinMuxSet(IOCON, 0, 14, IOCON_FUNC6 | IOCON_DIGITAL_EN);
    usart_init();
    i2c_init();

    char text[] = "The EEPROM remembers\r\n";
    write(PLACE, text, FIRST);
    if (write(PLACE + FIRST, text + FIRST, sizeof text - 1 - FIRST) == 0) {
        USART_WriteBlocking(USART0, (const uint8_t *)"It was not busy\r\n", 17);
    }
    uint8_t back[sizeof text - 1];
    status_t status;
    while ((status = read(PLACE, back, sizeof back)) == kStatus_I2C_Nak ||
           status == kStatus_I2C_Addr_Nak) {
    }
    USART_WriteBlocking(USART0, back, sizeof back);
    while (true) {
        __WFI();
    }
}
