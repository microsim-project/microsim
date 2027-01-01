// Captures frames of 16 bytes by 4 lines from a camera with the DCMI, by DMA: one
// frame, a window of one, two frames in a row, and one with embedded codes. Then
// the PSSI on the same pins receives and sends, polled and by DMA.
//
// D0 to D3 are on PC6 to PC9, D4 on PC11, D5 on PB6, D6 on PB8, D7 on PB9,
// PIXCLK on PA6, HSYNC on PA4 and VSYNC on PB7. The PSSI has PDCK, DE and RDY on
// the last three.
#include "bench.h"

#define WIDTH 16
#define HEIGHT 4
#define BYTES 64

static DCMI_HandleTypeDef dcmi = {.Instance = DCMI};
static PSSI_HandleTypeDef pssi = {.Instance = PSSI};
static DMA_HandleTypeDef dma;
static uint32_t words[2 * WIDTH * HEIGHT / 4];
static volatile uint32_t is_frame, is_sent, is_received, lines;
static int is_pssi;

void DCMI_PSSI_IRQHandler(void) {
    if (is_pssi)
        HAL_PSSI_IRQHandler(&pssi);
    else
        HAL_DCMI_IRQHandler(&dcmi);
}

void GPDMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&dma);
}

void HAL_DCMI_FrameEventCallback(DCMI_HandleTypeDef *of) {
    (void)of;
    is_frame = 1;
}

void HAL_DCMI_LineEventCallback(DCMI_HandleTypeDef *of) {
    (void)of;
    lines++;
}

void HAL_PSSI_TxCpltCallback(PSSI_HandleTypeDef *of) {
    (void)of;
    is_sent = 1;
}

void HAL_PSSI_RxCpltCallback(PSSI_HandleTypeDef *of) {
    (void)of;
    is_received = 1;
}

// The byte in column `x` of line `y`, as the camera sends it.
static uint8_t pixel(uint32_t x, uint32_t y, uint32_t frame) {
    return (uint8_t)(0x10 * (y + 1) + x + 0x40 * frame);
}

static void clear(void) {
    for (uint32_t i = 0; i < sizeof words / 4; i++)
        words[i] = 0;
}

// Set up the channel for words.
static void setup_words(uint32_t direction) {
    setup_dma(&dma, GPDMA1_Channel1, direction, GPDMA1_REQUEST_DCMI_PSSI);
    dma.Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
    dma.Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
    TRY(HAL_DMA_Init(&dma));
}

static void capture(uint32_t mode, uint32_t length, const char *text) {
    clear();
    lines = 0;
    TRY(HAL_DCMI_Init(&dcmi));
    TRY(HAL_DCMI_Start_DMA(&dcmi, mode, (uint32_t)words, length));
    say(text);
    AWAIT(is_frame);
    EXPECT(HAL_DCMI_GetError(&dcmi) == HAL_DCMI_ERROR_NONE);
}

// Check that `words` have `frames` frames of the window from `x` and `y` on.
static void expect_frames(uint32_t x, uint32_t y, uint32_t width, uint32_t height,
                          uint32_t frames) {
    const uint8_t *at = (const uint8_t *)words;
    for (uint32_t frame = 0; frame < frames; frame++)
        for (uint32_t line = 0; line < height; line++)
            for (uint32_t column = 0; column < width; column++)
                EXPECT(*at++ == pixel(x + column, y + line, frame));
}

static void film(void) {
    __HAL_RCC_DCMI_PSSI_CLK_ENABLE();
    setup_words(DMA_PERIPH_TO_MEMORY);
    __HAL_LINKDMA(&dcmi, DMA_Handle, dma);
    dcmi.Init.SynchroMode = DCMI_SYNCHRO_HARDWARE;
    dcmi.Init.PCKPolarity = DCMI_PCKPOLARITY_RISING;
    dcmi.Init.VSPolarity = DCMI_VSPOLARITY_HIGH;
    dcmi.Init.HSPolarity = DCMI_HSPOLARITY_LOW;
    dcmi.Init.CaptureRate = DCMI_CR_ALL_FRAME;
    dcmi.Init.ExtendedDataMode = DCMI_EXTEND_DATA_8B;
    dcmi.Init.JPEGMode = DCMI_JPEG_DISABLE;

    capture(DCMI_MODE_SNAPSHOT, WIDTH * HEIGHT / 4, "snapshot\n");
    expect_frames(0, 0, WIDTH, HEIGHT, 1);
    report("lines", lines);
    TRY(HAL_DCMI_Stop(&dcmi));

    TRY(HAL_DCMI_ConfigCrop(&dcmi, 4, 1, 8 - 1, 2 - 1));
    TRY(HAL_DCMI_EnableCrop(&dcmi));
    capture(DCMI_MODE_SNAPSHOT, 8 * 2 / 4, "window\n");
    expect_frames(4, 1, 8, 2, 1);
    TRY(HAL_DCMI_Stop(&dcmi));
    TRY(HAL_DCMI_DisableCrop(&dcmi));

    capture(DCMI_MODE_CONTINUOUS, 2 * WIDTH * HEIGHT / 4, "two\n");
    expect_frames(0, 0, WIDTH, HEIGHT, 2);
    TRY(HAL_DCMI_Stop(&dcmi));

    dcmi.Init.SynchroMode = DCMI_SYNCHRO_EMBEDDED;
    dcmi.Init.SyncroCode = (DCMI_CodesInitTypeDef){
        .FrameStartCode = 0xAB,
        .LineStartCode = 0x80,
        .LineEndCode = 0x9D,
        .FrameEndCode = 0xB6,
    };
    DCMI_SyncUnmaskTypeDef unmask = {0xFF, 0xFF, 0xFF, 0xFF};
    TRY(HAL_DCMI_ConfigSyncUnmask(&dcmi, &unmask));
    capture(DCMI_MODE_SNAPSHOT, WIDTH * HEIGHT / 4, "codes\n");
    expect_frames(0, 0, WIDTH, HEIGHT, 1);
    TRY(HAL_DCMI_Stop(&dcmi));
    TRY(HAL_DCMI_DeInit(&dcmi));
}

// Have `words` hold the bytes that a transfer with `seed` has.
static void fill(uint32_t seed) {
    for (uint32_t i = 0; i < BYTES; i++)
        ((uint8_t *)words)[i] = (uint8_t)(3 * i + seed);
}

static void expect_bytes(uint32_t seed) {
    for (uint32_t i = 0; i < BYTES; i++)
        EXPECT(((uint8_t *)words)[i] == (uint8_t)(3 * i + seed));
}

static void transfer(void) {
    is_pssi = 1;
    pssi.Init.BusWidth = HAL_PSSI_8LINES;
    pssi.Init.DataWidth = HAL_PSSI_8BITS;
    pssi.Init.ControlSignal = HAL_PSSI_DE_RDY_ALT_ENABLE;
    pssi.Init.DataEnablePolarity = HAL_PSSI_DEPOL_ACTIVE_HIGH;
    pssi.Init.ReadyPolarity = HAL_PSSI_RDYPOL_ACTIVE_HIGH;
    pssi.Init.ClockPolarity = HAL_PSSI_RISING_EDGE;
    TRY(HAL_PSSI_Init(&pssi));

    clear();
    say("receive\n");
    TRY(HAL_PSSI_Receive(&pssi, (uint8_t *)words, BYTES, 100));
    expect_bytes(1);
    HAL_PSSI_DISABLE(&pssi);

    clear();
    setup_words(DMA_PERIPH_TO_MEMORY);
    __HAL_LINKDMA(&pssi, hdmarx, dma);
    pssi.Init.DataWidth = HAL_PSSI_32BITS;
    TRY(HAL_PSSI_Receive_DMA(&pssi, words, BYTES));
    say("receive by dma\n");
    AWAIT(is_received);
    expect_bytes(2);
    HAL_PSSI_DISABLE(&pssi);

    fill(3);
    say("send\n");
    TRY(HAL_PSSI_Transmit(&pssi, (uint8_t *)words, BYTES, 100));
    // The last bytes are still in the FIFO.
    while (!(HAL_PSSI_GET_STATUS(&pssi, PSSI_FLAG_RTT4B)))
        ;
    HAL_Delay(1);

    fill(4);
    setup_words(DMA_MEMORY_TO_PERIPH);
    __HAL_LINKDMA(&pssi, hdmatx, dma);
    say("send by dma\n");
    TRY(HAL_PSSI_Transmit_DMA(&pssi, words, BYTES));
    AWAIT(is_sent);
    HAL_Delay(1);
    EXPECT(HAL_PSSI_GetError(&pssi) == HAL_PSSI_ERROR_NONE);
}

int main(void) {
    start();
    setup(GPIOC, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_11, GPIO_MODE_AF_PP,
          GPIO_NOPULL, GPIO_AF10_DCMI);
    setup(GPIOC, GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF4_DCMI);
    setup(GPIOB, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF10_DCMI);
    setup(GPIOA, GPIO_PIN_4, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF10_DCMI);
    setup(GPIOA, GPIO_PIN_6, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF4_DCMI);
    HAL_NVIC_EnableIRQ(DCMI_PSSI_IRQn);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
    film();
    transfer();
    say("done\n");
    for (;;)
        ;
}
