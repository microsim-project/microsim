// The LTDC shows two pictures on a panel of 480 by 272 pixels: one in a PSRAM,
// an APS512XXN-OBR that the HSPI has on 16 lines at 160 MHz, and a round one
// that the GFXMMU keeps in the RAM without its corners.
//
// The PSRAM has CE# on PH9, CLK on PI3, DQS0 and DQS1 on PI2 and PI8, and DQ0 to
// DQ15 on PH10 to PH15, PI0, PI1, PI9 to PI15 and PJ0. The panel has B0 to B7 on
// PE4, PB2, PD14, PD15, PD0, PD1, PE7 and PE8, G0 to G7 on PE5, PE6 and PE9 to
// PE14, R0 to R7 on PE2, PE3, PE15 and PD8 to PD12, HSD on PE0, VSD on PE1, DEN on
// PD6, CLKIN on PD3 and STBYB on PC6.
#include "bench.h"

#include <string.h>

#define WIDTH 480
#define HEIGHT 272

#define PSRAM HSPI1_BASE
// The picture in the PSRAM, which is over ends of its rows of 2048 bytes. It is
// small, as each word on the 16 lines takes long to simulate.
#define PICTURE (PSRAM + 0x100700)
#define PICTURE_WIDTH 128
#define PICTURE_HEIGHT 64
#define PICTURE_LEFT 40
#define PICTURE_TOP 30
// By AP Memory's datasheet, revision 1.3: sections 6.1 and 7, tables 4 to 6 and
// 17 to 21.
#define READ 0x20
#define WRITE 0xA0
#define REGISTER_WRITE 0xC0
#define GLOBAL_RESET 0xFF

// The round picture: its radius, the square it is in, and where that is on the
// panel. A block of the GFXMMU has 16 bytes, which are 16 pixels here.
#define RADIUS 120
#define SQUARE (2 * RADIUS)
#define LEFT ((WIDTH - SQUARE) / 2)
#define TOP ((HEIGHT - SQUARE) / 2)
#define BLOCK 16
// 192 blocks.
#define VIRTUAL_LINE 3072

static XSPI_HandleTypeDef hspi = {.Instance = HSPI1};
static LTDC_HandleTypeDef ltdc = {.Instance = LTDC};
static GFXMMU_HandleTypeDef gfxmmu = {.Instance = GFXMMU};
static uint8_t disc[SQUARE * SQUARE] __attribute__((aligned(BLOCK)));
static volatile uint32_t frames, is_reloaded;

void LTDC_IRQHandler(void) {
    HAL_LTDC_IRQHandler(&ltdc);
}

void LTDC_ER_IRQHandler(void) {
    HAL_LTDC_IRQHandler(&ltdc);
}

void HAL_LTDC_LineEventCallback(LTDC_HandleTypeDef *of) {
    frames++;
    TRY(HAL_LTDC_ProgramLineEvent(of, ltdc.Init.AccumulatedActiveH + 1));
}

void HAL_LTDC_ReloadEventCallback(LTDC_HandleTypeDef *of) {
    EXPECT(of == &ltdc);
    is_reloaded = 1;
}

static void setup_pins(void) {
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOI_CLK_ENABLE();
    __HAL_RCC_GPIOJ_CLK_ENABLE();
    GPIO_InitTypeDef init = {
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
        .Alternate = GPIO_AF8_HSPI1,
    };
    init.Pin = GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 |
               GPIO_PIN_15;
    HAL_GPIO_Init(GPIOH, &init);
    init.Pin = GPIO_PIN_ALL & ~(GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7);
    HAL_GPIO_Init(GPIOI, &init);
    init.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOJ, &init);
}

static void command(uint32_t type, uint32_t instruction, uint32_t address, uint32_t lines,
                    uint32_t length, uint32_t dummies, uint32_t dqs) {
    XSPI_RegularCmdTypeDef command = {
        .OperationType = type,
        .IOSelect = HAL_XSPI_SELECT_IO_7_0,
        .Instruction = instruction,
        .InstructionMode = HAL_XSPI_INSTRUCTION_8_LINES,
        .InstructionWidth = HAL_XSPI_INSTRUCTION_8_BITS,
        .InstructionDTRMode = HAL_XSPI_INSTRUCTION_DTR_DISABLE,
        .Address = address,
        .AddressMode = HAL_XSPI_ADDRESS_8_LINES,
        .AddressWidth = HAL_XSPI_ADDRESS_32_BITS,
        .AddressDTRMode = HAL_XSPI_ADDRESS_DTR_ENABLE,
        .AlternateBytesMode = HAL_XSPI_ALT_BYTES_NONE,
        .DataMode = lines,
        .DataLength = length,
        .DataDTRMode = HAL_XSPI_DATA_DTR_ENABLE,
        .DummyCycles = dummies,
        .DQSMode = dqs,
        .SIOOMode = HAL_XSPI_SIOO_INST_EVERY_CMD,
    };
    if (instruction == GLOBAL_RESET) {
        command.AddressWidth = HAL_XSPI_ADDRESS_24_BITS;
        command.AddressDTRMode = HAL_XSPI_ADDRESS_DTR_DISABLE;
        command.DataDTRMode = HAL_XSPI_DATA_DTR_DISABLE;
    }
    TRY(HAL_XSPI_Command(&hspi, &command, 100));
}

static void write_register(uint32_t number, uint8_t value) {
    uint8_t bytes[2] = {value, value};
    command(HAL_XSPI_OPTYPE_COMMON_CFG, REGISTER_WRITE, number, HAL_XSPI_DATA_8_LINES, 2, 0,
            HAL_XSPI_DQS_DISABLE);
    TRY(HAL_XSPI_Transmit(&hspi, bytes, 100));
}

static void setup_psram(void) {
    __HAL_RCC_HSPI1_CLK_ENABLE();
    hspi.Init = (XSPI_InitTypeDef){
        .FifoThresholdByte = 4,
        .MemoryMode = HAL_XSPI_SINGLE_MEM,
        .MemoryType = HAL_XSPI_MEMTYPE_APMEM_16BITS,
        .MemorySize = HAL_XSPI_SIZE_512MB,
        .ChipSelectHighTimeCycle = 5,
        .FreeRunningClock = HAL_XSPI_FREERUNCLK_DISABLE,
        .ClockMode = HAL_XSPI_CLOCK_MODE_0,
        .WrapSize = HAL_XSPI_WRAP_NOT_SUPPORTED,
        // 80 MHz, until the PSRAM has the latency for more.
        .ClockPrescaler = 1,
        .SampleShifting = HAL_XSPI_SAMPLE_SHIFT_NONE,
        .DelayHoldQuarterCycle = HAL_XSPI_DHQC_DISABLE,
        .ChipSelectBoundary = HAL_XSPI_BONDARYOF_16KB,
        // CE# is low for 4 us at most, for the PSRAM's refresh: in clocks.
        .Refresh = 600,
    };
    TRY(HAL_XSPI_Init(&hspi));
    HAL_Delay(1);
    command(HAL_XSPI_OPTYPE_COMMON_CFG, GLOBAL_RESET, 0, HAL_XSPI_DATA_NONE, 0, 0,
            HAL_XSPI_DQS_DISABLE);
    HAL_Delay(1);
    // A latency of 6 clocks for reads and writes, and 16 lines.
    write_register(0, 3 << 2);
    write_register(4, 6 << 5);
    write_register(8, 1 << 6 | 5);
    TRY(HAL_XSPI_SetClockPrescaler(&hspi, 0));

    // In the HAL's own modes, then in its window.
    uint8_t bytes[32], back[32];
    for (uint32_t i = 0; i < sizeof bytes; i++)
        bytes[i] = (uint8_t)(0xA7 * (i + 1));
    command(HAL_XSPI_OPTYPE_COMMON_CFG, WRITE, 0x3FFFFE0, HAL_XSPI_DATA_16_LINES, sizeof bytes, 5,
            HAL_XSPI_DQS_ENABLE);
    TRY(HAL_XSPI_Transmit(&hspi, bytes, 100));
    command(HAL_XSPI_OPTYPE_COMMON_CFG, READ, 0x3FFFFE0, HAL_XSPI_DATA_16_LINES, sizeof back, 5,
            HAL_XSPI_DQS_ENABLE);
    TRY(HAL_XSPI_Receive(&hspi, back, 100));
    EXPECT(memcmp(bytes, back, sizeof bytes) == 0);
    say("psram\n");

    command(HAL_XSPI_OPTYPE_READ_CFG, READ, 0, HAL_XSPI_DATA_16_LINES, 1, 5, HAL_XSPI_DQS_ENABLE);
    command(HAL_XSPI_OPTYPE_WRITE_CFG, WRITE, 0, HAL_XSPI_DATA_16_LINES, 1, 5, HAL_XSPI_DQS_ENABLE);
    XSPI_MemoryMappedTypeDef mapped = {
        .TimeOutActivation = HAL_XSPI_TIMEOUT_COUNTER_ENABLE,
        .TimeoutPeriodClock = 64,
    };
    TRY(HAL_XSPI_MemoryMapped(&hspi, &mapped));
    EXPECT(*(volatile uint8_t *)(PSRAM + 0x3FFFFE1) == bytes[1]);
    *(volatile uint8_t *)(PSRAM + 0x801) = 0x12;
    *(volatile uint16_t *)(PSRAM + 0x802) = 0x3456;
    *(volatile uint8_t *)(PSRAM + 0x800) = 0x78;
    EXPECT(*(volatile uint32_t *)(PSRAM + 0x800) == 0x34561278);
    say("mapped\n");
}

// The typical timings of page 6 of Newhaven's specification, revision 10, with a
// CLKIN of 9 MHz. The lines change as it rises, and the panel takes them as it
// falls.
static void setup_ltdc(void) {
    RCC_PeriphCLKInitTypeDef clock = {
        .PeriphClockSelection = RCC_PERIPHCLK_LTDC,
        .LtdcClockSelection = RCC_LTDCCLKSOURCE_PLL3,
        .PLL3 = {
            .PLL3Source = RCC_PLLSOURCE_HSE,
            .PLL3M = 4,
            .PLL3N = 90,
            .PLL3P = 8,
            .PLL3Q = 8,
            .PLL3R = 40,
            .PLL3RGE = RCC_PLLVCIRANGE_0,
            .PLL3FRACN = 0,
            .PLL3ClockOut = RCC_PLL3_DIVR,
        },
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clock));
    __HAL_RCC_LTDC_CLK_ENABLE();
    ltdc.Init = (LTDC_InitTypeDef){
        .HSPolarity = LTDC_HSPOLARITY_AL,
        .VSPolarity = LTDC_VSPOLARITY_AL,
        .DEPolarity = LTDC_DEPOLARITY_AL,
        .PCPolarity = LTDC_PCPOLARITY_IIPC,
        .HorizontalSync = 4 - 1,
        .VerticalSync = 4 - 1,
        .AccumulatedHBP = 43 - 1,
        .AccumulatedVBP = 12 - 1,
        .AccumulatedActiveW = 43 + WIDTH - 1,
        .AccumulatedActiveH = 12 + HEIGHT - 1,
        .TotalWidth = 43 + WIDTH + 8 - 1,
        .TotalHeigh = 12 + HEIGHT + 8 - 1,
        .Backcolor = {.Red = 0x10, .Green = 0x30, .Blue = 0x50},
    };
    TRY(HAL_LTDC_Init(&ltdc));
    HAL_NVIC_EnableIRQ(LTDC_IRQn);
    HAL_NVIC_EnableIRQ(LTDC_ER_IRQn);
    setup(GPIOB, GPIO_PIN_2, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF8_LTDC);
    setup(GPIOD, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_6 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 |
          GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_14 | GPIO_PIN_15, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF8_LTDC);
    setup(GPIOD, GPIO_PIN_3, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF8_LTDC);
    setup(GPIOE, GPIO_PIN_ALL, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF8_LTDC);
}

// Wait until the panel has had `count` frames more, and nothing went wrong.
static void show(uint32_t count) {
    uint32_t until = frames + count;
    for (uint32_t since = HAL_GetTick(); frames != until;) {
        EXPECT(HAL_GetTick() - since < 100);
        __WFI();
    }
    EXPECT(ltdc.ErrorCode == HAL_LTDC_ERROR_NONE);
}

static LTDC_LayerCfgTypeDef layer = {
    .WindowX0 = PICTURE_LEFT,
    .WindowX1 = PICTURE_LEFT + PICTURE_WIDTH,
    .WindowY0 = PICTURE_TOP,
    .WindowY1 = PICTURE_TOP + PICTURE_HEIGHT,
    .PixelFormat = LTDC_PIXEL_FORMAT_RGB565,
    .Alpha = 255,
    // With the alpha of the pixels, so that the default colour around the window,
    // whose alpha is 0, leaves the background.
    .BlendingFactor1 = LTDC_BLENDING_FACTOR1_PAxCA,
    .BlendingFactor2 = LTDC_BLENDING_FACTOR2_PAxCA,
    .FBStartAdress = PICTURE,
    .ImageWidth = PICTURE_WIDTH,
    .ImageHeight = PICTURE_HEIGHT,
};

// Squares of 8 by 8 pixels, which the test knows too.
static void show_from_psram(void) {
    volatile uint32_t *to = (volatile uint32_t *)PICTURE;
    for (uint32_t y = 0; y < PICTURE_HEIGHT; y++)
        for (uint32_t x = 0; x < PICTURE_WIDTH / 8; x++) {
            uint32_t pixel = (x * 0x0421 ^ y / 8 * 0x1803) & 0xFFFF;
            for (uint32_t i = 0; i < 4; i++)
                *to++ = pixel << 16 | pixel;
        }
    TRY(HAL_LTDC_ConfigLayer(&ltdc, &layer, LTDC_LAYER_1));
    TRY(HAL_LTDC_ProgramLineEvent(&ltdc, ltdc.Init.AccumulatedActiveH + 1));
    show(3);
    say("from the psram\n");
}

// Half the width of the disc in its line `y`.
static uint32_t half_width(uint32_t y) {
    int32_t dy = 2 * (int32_t)y + 1 - SQUARE;
    uint32_t half = RADIUS;
    while ((int32_t)((2 * half - 1) * (2 * half - 1)) + dy * dy > SQUARE * SQUARE)
        half--;
    return half;
}

static void setup_gfxmmu(void) {
    __HAL_RCC_GFXMMU_CLK_ENABLE();
    gfxmmu.Init = (GFXMMU_InitTypeDef){
        .BlocksPerLine = GFXMMU_192BLOCKS,
        // What is not in the RAM has colour 1.
        .DefaultValue = 0x01010101,
        .Buffers = {.Buf0Address = (uint32_t)disc},
        .CachePrefetch = {.Activation = DISABLE},
        .Interrupts = {.Activation = DISABLE},
    };
    TRY(HAL_GFXMMU_Init(&gfxmmu));
    TRY(HAL_GFXMMU_DisableLutLines(&gfxmmu, 0, 1024));
    uint32_t used = 0;
    for (uint32_t y = 0; y < SQUARE; y++) {
        uint32_t half = half_width(y);
        GFXMMU_LutLineTypeDef line = {
            .LineNumber = y,
            .LineStatus = GFXMMU_LUT_LINE_ENABLE,
            .FirstVisibleBlock = (RADIUS - half) / BLOCK,
            .LastVisibleBlock = (RADIUS + half - 1) / BLOCK,
        };
        line.LineOffset = ((int32_t)used - (int32_t)line.FirstVisibleBlock) * BLOCK;
        TRY(HAL_GFXMMU_ConfigLutLine(&gfxmmu, &line));
        used += line.LastVisibleBlock - line.FirstVisibleBlock + 1;
    }
    report("blocks", used);
}

static void show_through_gfxmmu(void) {
    // Colour 0 is for the corners that are in the RAM, and 2 to 9 are for the disc.
    static const uint32_t colours[10] = {
        0x204060, 0x406080, 0xFF0000, 0x00FF00, 0x0000FF, 0xFFFF00, 0xFF00FF, 0x00FFFF, 0xFFFFFF,
        0x808080,
    };
    for (uint32_t y = 0; y < SQUARE; y++) {
        uint32_t half = half_width(y);
        volatile uint8_t *line = (volatile uint8_t *)GFXMMU_VIRTUAL_BUFFER0_BASE + y * VIRTUAL_LINE;
        for (uint32_t x = RADIUS - half; x < RADIUS + half; x++)
            line[x] = 2 + ((x ^ y) / BLOCK & 7);
    }
    EXPECT(GFXMMU->SR == 0);
    // In the next vertical blanking, and not within a frame.
    layer.WindowX0 = LEFT;
    layer.WindowX1 = LEFT + SQUARE;
    layer.WindowY0 = TOP;
    layer.WindowY1 = TOP + SQUARE;
    layer.PixelFormat = LTDC_PIXEL_FORMAT_L8;
    layer.FBStartAdress = GFXMMU_VIRTUAL_BUFFER0_BASE;
    layer.ImageWidth = VIRTUAL_LINE;
    layer.ImageHeight = SQUARE;
    // A CLUT is for a blanking period, which the line event begins.
    show(1);
    TRY(HAL_LTDC_ConfigCLUT(&ltdc, colours, 10, LTDC_LAYER_1));
    TRY(HAL_LTDC_ConfigLayer_NoReload(&ltdc, &layer, LTDC_LAYER_1));
    TRY(HAL_LTDC_EnableCLUT_NoReload(&ltdc, LTDC_LAYER_1));
    TRY(HAL_LTDC_Reload(&ltdc, LTDC_RELOAD_VERTICAL_BLANKING));
    AWAIT(is_reloaded);
    show(2);
    say("through the gfxmmu\n");
}

int main(void) {
    start();
    setup_pins();
    setup_psram();
    setup_ltdc();
    // The panel wakes 10 ms after its supply at the soonest: page 10.
    HAL_Delay(10);
    setup(GPIOC, GPIO_PIN_6, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
    show_from_psram();
    setup_gfxmmu();
    show_through_gfxmmu();
    say("done\n");
    for (;;)
        __WFI();
}
