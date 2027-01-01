// A W29N01HV on the FSMC, a NAND flash of 128 MB, through the HAL's NAND driver:
// with the FSMC waiting for the memory, and then with an interrupt and the
// memory's status instead.
//
// IO0 to IO7 are on PD14, PD15, PD0, PD1 and PE7 to PE10, CLE on PD11, ALE on
// PD12, #CE on PG9, #RE on PD4 and #WE on PD5. RY/#BY, with a pull-up, is on PD6,
// which is NWAIT, and on PG7, which is INT.
#include "bench.h"

#include <string.h>

#define PAGE 2048
#define SPARE 64

static NAND_HandleTypeDef nand = {
    .Instance = FMC_NAND_DEVICE,
    .Init = {
        .NandBank = FMC_NAND_BANK3,
        .Waitfeature = FMC_NAND_WAIT_FEATURE_ENABLE,
        .MemoryDataWidth = FMC_NAND_MEM_BUS_WIDTH_8,
        .EccComputation = FMC_NAND_ECC_DISABLE,
        .ECCPageSize = FMC_NAND_ECC_PAGE_SIZE_2048BYTE,
        // tWHR of 60 ns and tADL of 70 ns.
        .TCLRSetupTime = 15,
        .TARSetupTime = 15,
    },
    .Config = {
        .PageSize = PAGE,
        .SpareAreaSize = SPARE,
        .BlockSize = 64,
        .BlockNbr = 1024,
        .PlaneNbr = 1,
        .PlaneSize = 1024,
        .ExtraCommandEnable = DISABLE,
    },
};
static uint8_t page[PAGE], back[PAGE], spare[SPARE], spare_back[SPARE];
static volatile uint32_t is_ready;

void FMC_IRQHandler(void) {
    HAL_NAND_IRQHandler(&nand);
}

// The HAL calls this for each flag that is set, enabled or not, and FEMPT is.
void HAL_NAND_ITCallback(NAND_HandleTypeDef *of) {
    if (__FMC_NAND_GET_FLAG(of->Instance, of->Init.NandBank, FMC_FLAG_RISING_EDGE))
        is_ready = 1;
}

static void setup_pins(void) {
    setup(GPIOD, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_11 |
          GPIO_PIN_12 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
    setup(GPIOE, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF12_FMC);
    setup(GPIOG, GPIO_PIN_7 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
}

static void setup_nand(void) {
    // The HAL has the commands in the common memory space too. So each access
    // holds for the 100 ns of tWB, after which RY/#BY is low.
    FMC_NAND_PCC_TimingTypeDef timing = {
        .SetupTime = 9,
        .WaitSetupTime = 4,
        .HoldSetupTime = 17,
        .HiZSetupTime = 0,
    };
    TRY(HAL_NAND_Init(&nand, &timing, &timing));
}

static void identify(void) {
    TRY(HAL_NAND_Reset(&nand));
    NAND_IDTypeDef id;
    TRY(HAL_NAND_Read_ID(&nand, &id));
    report("maker", id.Maker_Id);
    report("device", id.Device_Id);
}

// Blocks that the factory marked as bad, of the first 8: the first byte of the
// spare area of their first page is not FFh.
static void find_bad_blocks(void) {
    for (uint16_t block = 0; block < 8; block++) {
        NAND_AddressTypeDef at = {.Block = block};
        TRY(HAL_NAND_Read_SpareArea_8b(&nand, &at, spare_back, 1));
        if (spare_back[0] != 0xFF)
            report("bad", block);
    }
}

static void fill(uint32_t seed) {
    for (uint32_t i = 0; i < PAGE; i++)
        page[i] = (uint8_t)((i + seed) * 0x9E3779B1 >> 24);
    for (uint32_t i = 0; i < SPARE; i++)
        spare[i] = (uint8_t)(i + seed);
}

static void expect_page(const NAND_AddressTypeDef *at) {
    memset(back, 0, PAGE);
    TRY(HAL_NAND_Read_Page_8b(&nand, at, back, 1));
    EXPECT(memcmp(page, back, PAGE) == 0);
}

// The last page of a block and the first of the next.
static void keep_pages(void) {
    NAND_AddressTypeDef at = {.Page = 63, .Block = 3};
    TRY(HAL_NAND_Erase_Block(&nand, &at));
    EXPECT(HAL_NAND_Read_Status(&nand) == NAND_READY);
    fill(1);
    TRY(HAL_NAND_Write_Page_8b(&nand, &at, page, 1));
    TRY(HAL_NAND_Write_SpareArea_8b(&nand, &at, spare, 1));
    expect_page(&at);
    TRY(HAL_NAND_Read_SpareArea_8b(&nand, &at, spare_back, 1));
    EXPECT(memcmp(spare, spare_back, SPARE) == 0);
    EXPECT(HAL_NAND_Address_Inc(&nand, &at) == NAND_VALID_ADDRESS);
    EXPECT(at.Page == 0 && at.Block == 4);
    fill(2);
    TRY(HAL_NAND_Write_Page_8b(&nand, &at, page, 1));
    expect_page(&at);
    say("pages\n");
}

static uint32_t ecc_of(const NAND_AddressTypeDef *at) {
    uint32_t code;
    TRY(HAL_NAND_ECC_Enable(&nand));
    TRY(HAL_NAND_Read_Page_8b(&nand, at, back, 1));
    TRY(HAL_NAND_GetECC(&nand, &code, 10));
    TRY(HAL_NAND_ECC_Disable(&nand));
    return code;
}

// Two pages that differ in a bit, which their codes find. Only the reads have
// one: HAL_NAND_Write_Page_8b reads the status in the data section, which the
// ECC takes for more of the page.
static void correct(void) {
    NAND_AddressTypeDef at = {.Page = 1, .Block = 4};
    TRY(HAL_NAND_Write_Page_8b(&nand, &at, page, 1));
    uint32_t good = ecc_of(&at);
    at.Page = 2;
    page[1234] ^= 1 << 5;
    TRY(HAL_NAND_Write_Page_8b(&nand, &at, page, 1));
    uint32_t difference = good ^ ecc_of(&at), place = 0;
    // 2048 bytes have 14 pairs of bits, one of each for an address bit of 1.
    for (uint32_t line = 0; line < 14; line++) {
        uint32_t pair = difference >> 2 * line & 3;
        EXPECT(pair == 1 || pair == 2);
        place |= (pair >> 1) << line;
    }
    report("byte", place >> 3);
    report("bit", place & 7);
}

// Without the wait feature an erase ends with an interrupt, and the HAL polls
// the status for a page to read.
static void interrupt(void) {
    nand.Init.Waitfeature = FMC_NAND_WAIT_FEATURE_DISABLE;
    nand.Config.ExtraCommandEnable = ENABLE;
    setup_nand();
    __FMC_NAND_CLEAR_FLAG(nand.Instance, FMC_FLAG_RISING_EDGE);
    __FMC_NAND_ENABLE_IT(nand.Instance, FMC_IT_RISING_EDGE);
    HAL_NVIC_EnableIRQ(FMC_IRQn);
    NAND_AddressTypeDef at = {.Block = 3};
    TRY(HAL_NAND_Erase_Block(&nand, &at));
    EXPECT(HAL_NAND_Read_Status(&nand) == NAND_BUSY);
    AWAIT(is_ready);
    EXPECT(HAL_NAND_Read_Status(&nand) == NAND_READY);
    HAL_NVIC_DisableIRQ(FMC_IRQn);
    fill(3);
    TRY(HAL_NAND_Write_Page_8b(&nand, &at, page, 1));
    expect_page(&at);
    say("interrupt\n");
}

// A program that fails leaves the driver in an error until the next set-up.
static void fail_to_write(void) {
    NAND_AddressTypeDef at = {.Block = 6};
    EXPECT(HAL_NAND_Write_Page_8b(&nand, &at, page, 1) == HAL_ERROR);
    EXPECT(HAL_NAND_GetState(&nand) == HAL_NAND_STATE_ERROR);
    TRY(HAL_NAND_DeInit(&nand));
    setup_nand();
    TRY(HAL_NAND_Reset(&nand));
    say("worn\n");
}

int main(void) {
    start();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    // PG2 and on have a supply of their own.
    HAL_PWREx_EnableVddIO2();
    __HAL_RCC_FMC_CLK_ENABLE();
    setup_pins();
    setup_nand();
    // The memory starts within 5 ms.
    HAL_Delay(6);
    identify();
    find_bad_blocks();
    keep_pages();
    correct();
    interrupt();
    fail_to_write();
    say("done\n");
    for (;;)
        ;
}
