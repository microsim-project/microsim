// Erases and programs the last sector of the flash, protects it with the option
// bytes, which resets the chip, and sums a page with the CRC.
#include "bench.h"

// Sector 15.
#define SECTOR (FLASH_BASE + 15 * FLASH_SECTOR_SIZE)

int main(void) {
    static uint32_t page[FLASH_PAGE_SIZE / 4];
    uint32_t error;
    FLASH_OBProgramInitTypeDef options = {0};
    start();
    for (unsigned i = 0; i < FLASH_PAGE_SIZE / 4; i++)
        page[i] = 0x01010101 * i;
    HAL_FLASH_OBGetConfig(&options);
    TRY(HAL_FLASH_Unlock());
    if (options.WRPSector & OB_WRP_SECTOR_15) {
        say("protected\n");
#if defined(PY32F032x8) || defined(PY32L090xC)
        EXPECT(HAL_FLASH_Program(FLASH_TYPEPROGRAM_PAGE, SECTOR + FLASH_PAGE_SIZE, page)
               == HAL_ERROR);
        EXPECT(HAL_FLASH_GetError() == HAL_FLASH_ERROR_WRP);
#else
        // The HAL clears WRPERR and returns HAL_OK whether the page is programmed
        // or not.
        TRY(HAL_FLASH_Program(FLASH_TYPEPROGRAM_PAGE, SECTOR + FLASH_PAGE_SIZE, page));
#endif
        EXPECT(((volatile uint32_t *)SECTOR)[FLASH_PAGE_SIZE / 4 + 1] == 0xFFFFFFFF);
        say("refused\n");
        for (;;)
            ;
    }

    FLASH_EraseInitTypeDef sector = {
        .TypeErase = FLASH_TYPEERASE_SECTORERASE,
        .SectorAddress = SECTOR,
        .NbSectors = 1,
    };
    TRY(HAL_FLASH_Erase(&sector, &error));
    TRY(HAL_FLASH_Program(FLASH_TYPEPROGRAM_PAGE, SECTOR, page));
    for (unsigned i = 0; i < FLASH_PAGE_SIZE / 4; i++)
        EXPECT(((volatile uint32_t *)SECTOR)[i] == page[i]);
    EXPECT(*(volatile uint32_t *)(SECTOR + FLASH_PAGE_SIZE) == 0xFFFFFFFF);
    say("programmed\n");

    CRC_HandleTypeDef crc = {.Instance = CRC, CRC_DEFAULTS};
    __HAL_RCC_CRC_CLK_ENABLE();
    TRY(HAL_CRC_Init(&crc));
    report("crc", HAL_CRC_Calculate(&crc, page, FLASH_PAGE_SIZE / 4));

    options.OptionType = OPTIONBYTE_WRP;
    options.WRPSector = OB_WRP_SECTOR_15;
    TRY(HAL_FLASH_OB_Unlock());
    TRY(HAL_FLASH_OBProgram(&options));
    say("launch\n");
    HAL_FLASH_OB_Launch();
    fail(__LINE__);
}
