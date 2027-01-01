// An MT45W4MW16BCGB on the FSMC, a PSRAM of 8 MB, which the HAL's SRAM driver
// first sets up without a clock and then reads and writes in bursts at 80 MHz,
// by the CPU and by DMA.
//
// It has A0 to A5 on PF0 to PF5, A6 to A9 on PF12 to PF15, A10 to A15 on PG0 to
// PG5, A16 to A18 on PD11 to PD13, A19 to A21 on PE3 to PE5 and CRE on PE6, which
// is A22. DQ0 to DQ15 are on PD14, PD15, PD0, PD1, PE7 to PE15 and PD8 to PD10,
// CLK on PD3, ADV# on PB7, CE# on PD7, OE# on PD4, WE# on PD5, LB# on PE0, UB# on
// PE1 and WAIT on PD6.
#include "bench.h"

#include <string.h>

#define RAM FMC_BANK1_1
#define RAM_SIZE 0x800000
// The bus configuration register, by Micron's datasheet, revision F, figure 18:
// synchronous, with a variable latency of 3 clocks, WAIT low one clock before a
// delay, half the drive strength, and continuous bursts that do not wrap.
#define BCR (0b10 << 18 | 3 << 11 | 1 << 8 | 0b01 << 4 | 1 << 3 | 0b111)
// Where an access with CRE is for a register, which the address has.
#define REGISTER(value) (*(volatile uint16_t *)(RAM + (1 << 23) + 2 * (value)))

static SRAM_HandleTypeDef ram = {.Instance = FMC_NORSRAM_DEVICE, .Extended = FMC_NORSRAM_EXTENDED_DEVICE};
static DMA_HandleTypeDef dma;
static volatile uint32_t is_done;

void GPDMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&dma);
}

void HAL_SRAM_DMA_XferCpltCallback(DMA_HandleTypeDef *of) {
    EXPECT(of == &dma);
    is_done = 1;
}

static void setup_pins(void) {
    setup(GPIOB, GPIO_PIN_7, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
    setup(GPIOD, GPIO_PIN_ALL & ~GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
    setup(GPIOE, GPIO_PIN_ALL & ~GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
    setup(GPIOF, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
          GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF12_FMC);
    setup(GPIOG, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5,
          GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
}

// Write the memory's register without a clock, and read it back.
static void configure(void) {
    ram.Init = (FMC_NORSRAM_InitTypeDef){
        .NSBank = FMC_NORSRAM_BANK1,
        .DataAddressMux = FMC_DATA_ADDRESS_MUX_DISABLE,
        .MemoryType = FMC_MEMORY_TYPE_PSRAM,
        .MemoryDataWidth = FMC_NORSRAM_MEM_BUS_WIDTH_16,
        .BurstAccessMode = FMC_BURST_ACCESS_MODE_DISABLE,
        .WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_LOW,
        .WaitSignalActive = FMC_WAIT_TIMING_BEFORE_WS,
        .WriteOperation = FMC_WRITE_OPERATION_ENABLE,
        .WaitSignal = FMC_WAIT_SIGNAL_DISABLE,
        .ExtendedMode = FMC_EXTENDED_MODE_ENABLE,
        .AsynchronousWait = FMC_ASYNCHRONOUS_WAIT_DISABLE,
        .WriteBurst = FMC_WRITE_BURST_DISABLE,
        .ContinuousClock = FMC_CONTINUOUS_CLOCK_SYNC_ONLY,
        .WriteFifo = FMC_WRITE_FIFO_ENABLE,
        .PageSize = FMC_PAGE_SIZE_NONE,
        .NBLSetupTime = FMC_NBL_SETUPTIME_0,
        .MaxChipSelectPulse = DISABLE,
    };
    // For its 70 ns. In mode D ADV# rises before the address goes.
    FMC_NORSRAM_TimingTypeDef timing = {
        .AddressSetupTime = 3,
        .AddressHoldTime = 2,
        .DataSetupTime = 10,
        .DataHoldTime = 0,
        .BusTurnAroundDuration = 3,
        .CLKDivision = 2,
        .DataLatency = 2,
        .AccessMode = FMC_ACCESS_MODE_D,
    };
    TRY(HAL_SRAM_Init(&ram, &timing, &timing));
    // Not through the HAL, whose HAL_SRAM_Write_16b reads and writes a word for
    // an odd halfword.
    REGISTER(BCR) = 0;
    EXPECT(REGISTER(BCR) == (uint16_t)BCR);
    say("register\n");
}

// Have the FSMC read and write with a clock.
static void synchronise(void) {
    ram.Init.BurstAccessMode = FMC_BURST_ACCESS_MODE_ENABLE;
    ram.Init.WriteBurst = FMC_WRITE_BURST_ENABLE;
    ram.Init.WaitSignal = FMC_WAIT_SIGNAL_ENABLE;
    ram.Init.ExtendedMode = FMC_EXTENDED_MODE_DISABLE;
    // CE# is low for 4 us at most, for the refresh: in clocks.
    ram.Init.MaxChipSelectPulse = ENABLE;
    ram.Init.MaxChipSelectPulseTime = 300;
    // The latency that the HAL has is two more than DATLAT.
    FMC_NORSRAM_TimingTypeDef timing = {
        .AddressSetupTime = 0,
        .AddressHoldTime = 1,
        .DataSetupTime = 1,
        .DataHoldTime = 0,
        .BusTurnAroundDuration = 2,
        .CLKDivision = 2,
        .DataLatency = 2,
        .AccessMode = FMC_ACCESS_MODE_A,
    };
    TRY(HAL_SRAM_Init(&ram, &timing, NULL));
}

// Bytes, halfwords and words, at both ends and over the end of a row.
static void access_ram(void) {
    uint8_t bytes[6], bytes_back[6];
    for (uint32_t i = 0; i < sizeof bytes; i++)
        bytes[i] = (uint8_t)(0xA7 * (i + 1));
    TRY(HAL_SRAM_Write_8b(&ram, (uint32_t *)RAM, bytes, sizeof bytes));
    TRY(HAL_SRAM_Read_8b(&ram, (uint32_t *)RAM, bytes_back, sizeof bytes));
    EXPECT(memcmp(bytes, bytes_back, sizeof bytes) == 0);
    say("bytes\n");
    uint16_t halves[4] = {0x0123, 0x4567, 0x89AB, 0xCDEF}, halves_back[4];
    TRY(HAL_SRAM_Write_16b(&ram, (uint32_t *)(RAM + RAM_SIZE - 8), halves, 4));
    TRY(HAL_SRAM_Read_16b(&ram, (uint32_t *)(RAM + RAM_SIZE - 8), halves_back, 4));
    EXPECT(memcmp(halves, halves_back, sizeof halves) == 0);
    say("halfwords\n");
    uint32_t words[16], words_back[16];
    for (uint32_t i = 0; i < 16; i++)
        words[i] = 0x9E3779B9 * (i + 1);
    TRY(HAL_SRAM_Write_32b(&ram, (uint32_t *)(RAM + 0xE0), words, 16));
    TRY(HAL_SRAM_Read_32b(&ram, (uint32_t *)(RAM + 0xE0), words_back, 16));
    EXPECT(memcmp(words, words_back, sizeof words) == 0);
    say("words\n");
}

static void setup_words(uint32_t direction) {
    setup_dma(&dma, GPDMA1_Channel1, direction, DMA_REQUEST_SW);
    dma.Init.Direction = DMA_MEMORY_TO_MEMORY;
    dma.Init.SrcInc = DMA_SINC_INCREMENTED;
    dma.Init.DestInc = DMA_DINC_INCREMENTED;
    dma.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
    dma.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
    TRY(HAL_DMA_Init(&dma));
    __HAL_LINKDMA(&ram, hdma, dma);
}

static void access_by_dma(void) {
    static uint32_t words[64], back[64];
    for (uint32_t i = 0; i < 64; i++)
        words[i] = 0x01000193 * (i + 1);
    setup_words(DMA_MEMORY_TO_PERIPH);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
    TRY(HAL_SRAM_Write_DMA(&ram, (uint32_t *)(RAM + 0x10000), words, 64));
    AWAIT(is_done);
    // The DMA is done when its last writes are in the FSMC's FIFO, and the
    // settings are not to change under them. A read waits for them.
    EXPECT(*(volatile uint32_t *)(RAM + 0x10000) == words[0]);
    // From here on the HAL refuses to write.
    TRY(HAL_SRAM_WriteOperation_Disable(&ram));
    EXPECT(HAL_SRAM_Write_32b(&ram, (uint32_t *)RAM, words, 1) == HAL_ERROR);
    TRY(HAL_SRAM_Read_DMA(&ram, (uint32_t *)(RAM + 0x10000), back, 64));
    AWAIT(is_done);
    EXPECT(memcmp(words, back, sizeof words) == 0);
    EXPECT(HAL_SRAM_GetState(&ram) == HAL_SRAM_STATE_PROTECTED);
    say("dma\n");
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
    configure();
    synchronise();
    access_ram();
    access_by_dma();
    say("done\n");
    for (;;)
        ;
}
