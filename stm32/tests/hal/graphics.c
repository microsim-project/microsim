// The DMA2D fills, converts and blends images, polled and by interrupt, in the
// RAM and in two memories outside: an SRAM of 32 KB on the FSMC, and a flash
// with four data lines that OCTOSPI2 reaches through port 1 of the OCTOSPIM.
//
// The SRAM has D0 to D7 on PD14, PD15, PD0, PD1 and PE7 to PE10, A0 to A9 on PF0
// to PF5 and PF12 to PF15, A10 to A14 on PG0 to PG4, CE# on PD7, OE# on PD4 and
// WE# on PD5. The flash has CLK on PF10, /CS on PE11 and IO0 to IO3 on PE12 to
// PE15.
#include "bench.h"

#include <string.h>

// The images, in pixels, and the frame that some of them are in.
#define WIDTH 8
#define HEIGHT 4
#define STRIDE 12
#define PIXELS (WIDTH * HEIGHT)

#define SRAM FMC_BANK1_1
#define SPRITE 0x1000
#define FLASH_WINDOW OCTOSPI2_BASE

static DMA2D_HandleTypeDef dma2d = {.Instance = DMA2D};
static SRAM_HandleTypeDef sram = {.Instance = FMC_NORSRAM_DEVICE, .Extended = FMC_NORSRAM_EXTENDED_DEVICE};
static OSPI_HandleTypeDef flash = {.Instance = OCTOSPI2};
static uint16_t frame[STRIDE * (HEIGHT + 2)];
static volatile uint32_t is_done;

void DMA2D_IRQHandler(void) {
    HAL_DMA2D_IRQHandler(&dma2d);
}

static void done(DMA2D_HandleTypeDef *of) {
    EXPECT(of->ErrorCode == HAL_DMA2D_ERROR_NONE);
    is_done = 1;
}

// Set up the DMA2D for images of `mode` to the output format `color`, whose
// lines are `offset` pixels apart.
static void prepare(uint32_t mode, uint32_t color, uint32_t offset) {
    dma2d.Init.Mode = mode;
    dma2d.Init.ColorMode = color;
    dma2d.Init.OutputOffset = offset;
    dma2d.Init.AlphaInverted = DMA2D_REGULAR_ALPHA;
    dma2d.Init.RedBlueSwap = DMA2D_RB_REGULAR;
    dma2d.Init.BytesSwap = DMA2D_BYTES_REGULAR;
    dma2d.Init.LineOffsetMode = DMA2D_LOM_PIXELS;
    TRY(HAL_DMA2D_Init(&dma2d));
    dma2d.XferCpltCallback = done;
}

// Have layer 1, the foreground, or 0 read the format `color`, with lines that
// are `offset` pixels apart.
static void prepare_layer(uint32_t layer, uint32_t color, uint32_t offset) {
    dma2d.LayerCfg[layer] = (DMA2D_LayerCfgTypeDef){
        .InputOffset = offset,
        .InputColorMode = color,
        .AlphaMode = DMA2D_NO_MODIF_ALPHA,
        .InputAlpha = 0xFF,
        .AlphaInverted = DMA2D_REGULAR_ALPHA,
        .RedBlueSwap = DMA2D_RB_REGULAR,
    };
    TRY(HAL_DMA2D_ConfigLayer(&dma2d, layer));
}

// The RGB565 pixel `i` of the picture, and its colour with eight bits for each
// channel.
static uint16_t picture(uint32_t i) {
    return (uint16_t)(0x1234 + 0x0F3B * i);
}

static uint32_t wide(uint16_t pixel) {
    uint32_t red = pixel >> 11, green = pixel >> 5 & 0x3F, blue = pixel & 0x1F;
    red = red << 3 | red >> 2;
    green = green << 2 | green >> 4;
    blue = blue << 3 | blue >> 2;
    return red << 16 | green << 8 | blue;
}

// Fill a window in the middle of the frame, and nothing else of it.
static void fill(void) {
    prepare(DMA2D_R2M, DMA2D_OUTPUT_RGB565, STRIDE - WIDTH);
    TRY(HAL_DMA2D_Start(&dma2d, 0xFFFF8000, (uint32_t)&frame[STRIDE + 2], WIDTH, HEIGHT));
    TRY(HAL_DMA2D_PollForTransfer(&dma2d, 100));
    for (uint32_t y = 0; y < HEIGHT + 2; y++)
        for (uint32_t x = 0; x < STRIDE; x++) {
            int is_inside = y >= 1 && y <= HEIGHT && x >= 2 && x < 2 + WIDTH;
            EXPECT(frame[y * STRIDE + x] == (is_inside ? 0xFC00 : 0));
        }
    say("fill\n");
}

static void setup_sram(void) {
    setup(GPIOD, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_7 | GPIO_PIN_14 |
          GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF12_FMC);
    setup(GPIOE, GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF12_FMC);
    setup(GPIOF, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 |
          GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF12_FMC);
    setup(GPIOG, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4, GPIO_MODE_AF_PP,
          GPIO_NOPULL, GPIO_AF12_FMC);
    __HAL_RCC_FMC_CLK_ENABLE();
    sram.Init = (FMC_NORSRAM_InitTypeDef){
        .NSBank = FMC_NORSRAM_BANK1,
        .DataAddressMux = FMC_DATA_ADDRESS_MUX_DISABLE,
        .MemoryType = FMC_MEMORY_TYPE_SRAM,
        .MemoryDataWidth = FMC_NORSRAM_MEM_BUS_WIDTH_8,
        .BurstAccessMode = FMC_BURST_ACCESS_MODE_DISABLE,
        .WaitSignalPolarity = FMC_WAIT_SIGNAL_POLARITY_LOW,
        .WaitSignalActive = FMC_WAIT_TIMING_BEFORE_WS,
        .WriteOperation = FMC_WRITE_OPERATION_ENABLE,
        .WaitSignal = FMC_WAIT_SIGNAL_DISABLE,
        .ExtendedMode = FMC_EXTENDED_MODE_DISABLE,
        .AsynchronousWait = FMC_ASYNCHRONOUS_WAIT_DISABLE,
        .WriteBurst = FMC_WRITE_BURST_DISABLE,
        .ContinuousClock = FMC_CONTINUOUS_CLOCK_SYNC_ONLY,
        .WriteFifo = FMC_WRITE_FIFO_ENABLE,
        .PageSize = FMC_PAGE_SIZE_NONE,
        .NBLSetupTime = FMC_NBL_SETUPTIME_0,
        .MaxChipSelectPulse = DISABLE,
    };
    // For a memory of 55 ns.
    FMC_NORSRAM_TimingTypeDef timing = {
        .AddressSetupTime = 2,
        .AddressHoldTime = 15,
        .DataSetupTime = 10,
        .DataHoldTime = 0,
        .BusTurnAroundDuration = 3,
        .CLKDivision = 16,
        .DataLatency = 17,
        .AccessMode = FMC_ACCESS_MODE_A,
    };
    TRY(HAL_SRAM_Init(&sram, &timing, NULL));
}

// Write and read the SRAM's first bytes and its last ones.
static void access_sram(void) {
    uint8_t bytes[6], back[6];
    for (uint32_t i = 0; i < sizeof bytes; i++)
        bytes[i] = (uint8_t)(0xA7 * (i + 1));
    TRY(HAL_SRAM_Write_8b(&sram, (uint32_t *)SRAM, bytes, sizeof bytes));
    TRY(HAL_SRAM_Write_8b(&sram, (uint32_t *)(SRAM + 0x7FFA), bytes, sizeof bytes));
    TRY(HAL_SRAM_Read_8b(&sram, (uint32_t *)SRAM, back, sizeof back));
    EXPECT(memcmp(bytes, back, sizeof back) == 0);
    TRY(HAL_SRAM_Read_8b(&sram, (uint32_t *)(SRAM + 0x7FFA), back, sizeof back));
    EXPECT(memcmp(bytes, back, sizeof back) == 0);
    uint32_t words[2] = {0x01234567, 0x89ABCDEF}, words_back[2];
    TRY(HAL_SRAM_Write_32b(&sram, (uint32_t *)SRAM, words, 2));
    TRY(HAL_SRAM_Read_32b(&sram, (uint32_t *)SRAM, words_back, 2));
    EXPECT(memcmp(words, words_back, sizeof words) == 0);
    say("sram\n");
}

// Convert the picture in the RAM to ARGB8888 in the SRAM.
static void convert(void) {
    for (uint32_t i = 0; i < PIXELS; i++)
        frame[i] = picture(i);
    prepare(DMA2D_M2M_PFC, DMA2D_OUTPUT_ARGB8888, 0);
    prepare_layer(DMA2D_FOREGROUND_LAYER, DMA2D_INPUT_RGB565, 0);
    TRY(HAL_DMA2D_Start_IT(&dma2d, (uint32_t)frame, SRAM, WIDTH, HEIGHT));
    AWAIT(is_done);
    for (uint32_t i = 0; i < PIXELS; i++)
        EXPECT(((volatile uint32_t *)SRAM)[i] == (0xFF000000 | wide(picture(i))));
    say("convert\n");
}

static void setup_flash(void) {
    setup(GPIOF, GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF3_OCTOSPI1);
    setup(GPIOE, GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15,
          GPIO_MODE_AF_PP, GPIO_PULLUP, GPIO_AF10_OCTOSPI1);
    __HAL_RCC_OSPIM_CLK_ENABLE();
    __HAL_RCC_OSPI1_CLK_ENABLE();
    __HAL_RCC_OSPI2_CLK_ENABLE();
    flash.Init = (OSPI_InitTypeDef){
        .FifoThreshold = 4,
        .DualQuad = HAL_OSPI_DUALQUAD_DISABLE,
        .MemoryType = HAL_OSPI_MEMTYPE_MICRON,
        .DeviceSize = 21,
        .ChipSelectHighTime = 3,
        .FreeRunningClock = HAL_OSPI_FREERUNCLK_DISABLE,
        .ClockMode = HAL_OSPI_CLOCK_MODE_0,
        .WrapSize = HAL_OSPI_WRAP_NOT_SUPPORTED,
        .ClockPrescaler = 4,
        .SampleShifting = HAL_OSPI_SAMPLE_SHIFTING_HALFCYCLE,
        .DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE,
        .ChipSelectBoundary = 0,
        .DelayBlockBypass = HAL_OSPI_DELAY_BLOCK_BYPASSED,
    };
    TRY(HAL_OSPI_Init(&flash));
    OSPIM_CfgTypeDef ports = {
        .ClkPort = 1,
        .NCSPort = 1,
        .IOLowPort = HAL_OSPIM_IOPORT_1_LOW,
        .IOHighPort = HAL_OSPIM_IOPORT_NONE,
        .Req2AckTime = 1,
    };
    TRY(HAL_OSPIM_Config(&flash, &ports, 100));
}

// A command of the flash's. It has an address and no dummy cycles if `lines`
// says so, and `count` bytes of data on the lines of `data`.
static OSPI_RegularCmdTypeDef command(uint32_t instruction, uint32_t lines, uint32_t data,
                                      uint32_t count) {
    return (OSPI_RegularCmdTypeDef){
        .OperationType = HAL_OSPI_OPTYPE_COMMON_CFG,
        .Instruction = instruction,
        .InstructionMode = HAL_OSPI_INSTRUCTION_1_LINE,
        .InstructionSize = HAL_OSPI_INSTRUCTION_8_BITS,
        .Address = SPRITE,
        .AddressMode = lines,
        .AddressSize = HAL_OSPI_ADDRESS_24_BITS,
        .AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE,
        .DataMode = data,
        .NbData = count,
        .DQSMode = HAL_OSPI_DQS_DISABLE,
        .SIOOMode = HAL_OSPI_SIOO_INST_EVERY_CMD,
    };
}

// The ARGB4444 pixel `i` of the sprite.
static uint16_t sprite(uint32_t i) {
    return (uint16_t)(0x0F5A + 0x17B3 * i);
}

// Program the sprite into the flash, and have it in the address space.
static void setup_sprite(void) {
    OSPI_RegularCmdTypeDef identify =
        command(0x9F, HAL_OSPI_ADDRESS_NONE, HAL_OSPI_DATA_1_LINE, 3);
    uint8_t id[3];
    TRY(HAL_OSPI_Command(&flash, &identify, 100));
    TRY(HAL_OSPI_Receive(&flash, id, 100));
    EXPECT(id[0] == 0xEF && id[1] == 0x40 && id[2] == 0x15);

    uint16_t pixels[PIXELS];
    for (uint32_t i = 0; i < PIXELS; i++)
        pixels[i] = sprite(i);
    OSPI_RegularCmdTypeDef enable = command(0x06, HAL_OSPI_ADDRESS_NONE, HAL_OSPI_DATA_NONE, 0);
    OSPI_RegularCmdTypeDef program =
        command(0x32, HAL_OSPI_ADDRESS_1_LINE, HAL_OSPI_DATA_4_LINES, sizeof pixels);
    OSPI_RegularCmdTypeDef status = command(0x05, HAL_OSPI_ADDRESS_NONE, HAL_OSPI_DATA_1_LINE, 1);
    OSPI_AutoPollingTypeDef until_ready = {
        .Match = 0,
        .Mask = 1,
        .MatchMode = HAL_OSPI_MATCH_MODE_AND,
        .AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE,
        .Interval = 0x10,
    };
    TRY(HAL_OSPI_Command(&flash, &enable, 100));
    TRY(HAL_OSPI_Command(&flash, &program, 100));
    TRY(HAL_OSPI_Transmit(&flash, (uint8_t *)pixels, 100));
    TRY(HAL_OSPI_Command(&flash, &status, 100));
    TRY(HAL_OSPI_AutoPolling(&flash, &until_ready, 100));

    // Fast Read Quad I/O has a byte of mode bits after the address. The HAL wants
    // a command for writes too.
    OSPI_RegularCmdTypeDef read =
        command(0xEB, HAL_OSPI_ADDRESS_4_LINES, HAL_OSPI_DATA_4_LINES, 0);
    read.OperationType = HAL_OSPI_OPTYPE_READ_CFG;
    read.AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_4_LINES;
    read.AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
    read.AlternateBytes = 0xFF;
    read.DummyCycles = 4;
    TRY(HAL_OSPI_Command(&flash, &read, 100));
    program.OperationType = HAL_OSPI_OPTYPE_WRITE_CFG;
    TRY(HAL_OSPI_Command(&flash, &program, 100));
    OSPI_MemoryMappedTypeDef mapped = {
        .TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_ENABLE,
        .TimeOutPeriod = 0x20,
    };
    TRY(HAL_OSPI_MemoryMapped(&flash, &mapped));
    for (uint32_t i = 0; i < PIXELS; i++)
        EXPECT(((volatile uint16_t *)(FLASH_WINDOW + SPRITE))[i] == sprite(i));
    say("sprite\n");
}

// The channel of `shift` of the sprite's pixel over the picture's, which is
// opaque: RM0456 rev 7 section 19.3.6.
static uint32_t over(uint32_t i, uint32_t shift) {
    uint32_t alpha = (sprite(i) >> 12) * 0x11;
    uint32_t front = (sprite(i) >> shift / 2 & 0xF) * 0x11;
    uint32_t back = wide(picture(i)) >> shift & 0xFF;
    return (front * alpha + back * (255 - alpha)) / 255;
}

// Blend the sprite in the flash and the picture in the SRAM into the RAM.
static void blend(void) {
    prepare(DMA2D_M2M_BLEND, DMA2D_OUTPUT_RGB565, 0);
    prepare_layer(DMA2D_FOREGROUND_LAYER, DMA2D_INPUT_ARGB4444, 0);
    prepare_layer(DMA2D_BACKGROUND_LAYER, DMA2D_INPUT_ARGB8888, 0);
    TRY(HAL_DMA2D_BlendingStart_IT(&dma2d, FLASH_WINDOW + SPRITE, SRAM, (uint32_t)frame, WIDTH,
                                   HEIGHT));
    AWAIT(is_done);
    for (uint32_t i = 0; i < PIXELS; i++)
        EXPECT(frame[i] ==
               (over(i, 16) >> 3 << 11 | over(i, 8) >> 2 << 5 | over(i, 0) >> 3));
    say("blend\n");
}

int main(void) {
    start();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    // PG2 and on have a supply of their own.
    HAL_PWREx_EnableVddIO2();
    __HAL_RCC_DMA2D_CLK_ENABLE();
    HAL_NVIC_EnableIRQ(DMA2D_IRQn);
    fill();
    setup_sram();
    access_sram();
    convert();
    setup_flash();
    setup_sprite();
    blend();
    say("done\n");
    for (;;)
        ;
}
