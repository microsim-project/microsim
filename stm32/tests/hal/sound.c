// Plays to a DAC on SAI1's block A, SCK on PA8, FS on PA9 and SD on PA10, and
// takes it in again with block B, SD on PB5: polled, by interrupt and by DMA.
// Then it listens to a microphone on ADF1, CCK0 on PB3 and SDI0 on PB4, polled,
// by interrupt and with the sound activity detector, and to one on MDF1, CCK0 on
// PB8 and SDI0 on PB1, by DMA and with the out-of-limit detector.
#include "bench.h"

// 48 stereo frames, of 1 ms.
#define SAMPLES 96

static SAI_HandleTypeDef output = {.Instance = SAI1_Block_A};
static SAI_HandleTypeDef input = {.Instance = SAI1_Block_B};
static MDF_HandleTypeDef voice = {.Instance = ADF1_Filter0};
static MDF_HandleTypeDef motor = {.Instance = MDF1_Filter0};
static DMA_HandleTypeDef sends, receives;
static uint32_t sent[SAMPLES], received[SAMPLES];
static int32_t samples[16];
static volatile uint32_t is_sent, is_received, is_acquired, is_sound, is_outside, count;

void SAI1_IRQHandler(void) {
    HAL_SAI_IRQHandler(&output);
    HAL_SAI_IRQHandler(&input);
}

void ADF1_IRQHandler(void) {
    HAL_MDF_IRQHandler(&voice);
}

void MDF1_FLT0_IRQHandler(void) {
    HAL_MDF_IRQHandler(&motor);
}

void GPDMA1_Channel1_IRQHandler(void) {
    HAL_DMA_IRQHandler(&sends);
}

void GPDMA1_Channel2_IRQHandler(void) {
    HAL_DMA_IRQHandler(&receives);
}

void HAL_SAI_TxCpltCallback(SAI_HandleTypeDef *of) {
    (void)of;
    is_sent = 1;
}

void HAL_SAI_RxCpltCallback(SAI_HandleTypeDef *of) {
    (void)of;
    is_received = 1;
}

void HAL_MDF_AcqCpltCallback(MDF_HandleTypeDef *of) {
    if (of == &voice) {
        TRY(HAL_MDF_GetAcqValue(of, &samples[count++ % 16]));
        if (count % 16)
            return;
    }
    is_acquired = 1;
}

void HAL_MDF_SadCallback(MDF_HandleTypeDef *of) {
    (void)of;
    is_sound = 1;
}

void HAL_MDF_OldCallback(MDF_HandleTypeDef *of, uint32_t threshold) {
    TRY(HAL_MDF_OldStop_IT(of));
    EXPECT(threshold == MDF_OLD_HIGH_THRESHOLD);
    is_outside = 1;
}

// 12.288 MHz for the SAI from PLL2, with a VCO of 344 MHz on the MSIS, and the
// MSIK's 4 MHz for the filters.
static void start_clocks(void) {
    __HAL_RCC_MSIK_RANGE_CONFIG(RCC_MSIKRANGE_4);
    __HAL_RCC_MSIK_ENABLE();
    while (!__HAL_RCC_GET_FLAG(RCC_FLAG_MSIKRDY))
        ;
    RCC_PeriphCLKInitTypeDef clocks = {
        .PeriphClockSelection = RCC_PERIPHCLK_SAI1 | RCC_PERIPHCLK_ADF1 | RCC_PERIPHCLK_MDF1,
        .Sai1ClockSelection = RCC_SAI1CLKSOURCE_PLL2,
        .Adf1ClockSelection = RCC_ADF1CLKSOURCE_MSIK,
        .Mdf1ClockSelection = RCC_MDF1CLKSOURCE_MSIK,
        .PLL2 = {
            .PLL2Source = RCC_PLLSOURCE_MSI,
            .PLL2M = 1,
            .PLL2N = 86,
            .PLL2P = 28,
            .PLL2Q = 2,
            .PLL2R = 2,
            .PLL2RGE = RCC_PLLVCIRANGE_0,
            .PLL2FRACN = 131,
            .PLL2ClockOut = RCC_PLL2_DIVP,
        },
    };
    TRY(HAL_RCCEx_PeriphCLKConfig(&clocks));
    __HAL_RCC_SAI1_CLK_ENABLE();
    __HAL_RCC_ADF1_CLK_ENABLE();
    __HAL_RCC_MDF1_CLK_ENABLE();
}

// Set up a channel for words.
static void setup_words(DMA_HandleTypeDef *dma, DMA_Channel_TypeDef *channel, uint32_t direction,
                        uint32_t request) {
    setup_dma(dma, channel, direction, request);
    dma->Init.SrcDataWidth = DMA_SRC_DATAWIDTH_WORD;
    dma->Init.DestDataWidth = DMA_DEST_DATAWIDTH_WORD;
    TRY(HAL_DMA_Init(dma));
}

static void start_sai(void) {
    output.Init.AudioMode = SAI_MODEMASTER_TX;
    output.Init.Synchro = SAI_ASYNCHRONOUS;
    output.Init.OutputDrive = SAI_OUTPUTDRIVE_ENABLE;
    output.Init.FIFOThreshold = SAI_FIFOTHRESHOLD_HF;
    output.Init.AudioFrequency = SAI_AUDIO_FREQUENCY_48K;
    input.Init = output.Init;
    input.Init.AudioMode = SAI_MODESLAVE_RX;
    input.Init.Synchro = SAI_SYNCHRONOUS;
    TRY(HAL_SAI_InitProtocol(&output, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_24BIT, 2));
    TRY(HAL_SAI_InitProtocol(&input, SAI_I2S_STANDARD, SAI_PROTOCOL_DATASIZE_24BIT, 2));
}

// Have half of full scale on the left, and minus a quarter on the right, with
// low bits that differ.
static void renew(uint32_t seed) {
    for (uint32_t i = 0; i < SAMPLES; i++) {
        sent[i] = (i % 2 ? 0xE00000 : 0x400000) | (i + seed);
        received[i] = 0;
    }
}

static void expect_same(const char *text) {
    AWAIT(is_received);
    for (uint32_t i = 0; i < SAMPLES; i++)
        EXPECT(received[i] == sent[i]);
    TRY(HAL_SAI_Abort(&output));
    TRY(HAL_SAI_Abort(&input));
    say(text);
}

static void play(void) {
    setup(GPIOA, GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10, GPIO_MODE_AF_PP, GPIO_NOPULL,
          GPIO_AF13_SAI1);
    setup(GPIOB, GPIO_PIN_5, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF13_SAI1);
    setup_words(&sends, GPDMA1_Channel1, DMA_MEMORY_TO_PERIPH, GPDMA1_REQUEST_SAI1_A);
    setup_words(&receives, GPDMA1_Channel2, DMA_PERIPH_TO_MEMORY, GPDMA1_REQUEST_SAI1_B);
    __HAL_LINKDMA(&output, hdmatx, sends);
    __HAL_LINKDMA(&input, hdmarx, receives);
    start_sai();

    renew(0);
    TRY(HAL_SAI_Receive_DMA(&input, (uint8_t *)received, SAMPLES));
    TRY(HAL_SAI_Transmit(&output, (uint8_t *)sent, SAMPLES, 100));
    expect_same("polled\n");

    renew(0x100);
    TRY(HAL_SAI_Receive_IT(&input, (uint8_t *)received, SAMPLES));
    TRY(HAL_SAI_Transmit_IT(&output, (uint8_t *)sent, SAMPLES));
    AWAIT(is_sent);
    expect_same("interrupt\n");

    renew(0x200);
    TRY(HAL_SAI_Receive_DMA(&input, (uint8_t *)received, SAMPLES));
    TRY(HAL_SAI_Transmit_DMA(&output, (uint8_t *)sent, SAMPLES));
    AWAIT(is_sent);
    expect_same("dma\n");
}

// The mean of `samples`, which are in the upper 24 bits, and 100000 on top as the
// console has no signs.
static void report_mean(const char *name) {
    int32_t sum = 0;
    for (uint32_t i = 0; i < 16; i++)
        sum += samples[i] >> 8;
    report(name, (uint32_t)(sum / 16 + 100000));
}

static void start_filter(MDF_HandleTypeDef *filter) {
    filter->Init = (MDF_InitTypeDef){
        .CommonParam = {
            .ProcClockDivider = 1,
            .OutputClock = {
                .Activation = ENABLE,
                .Pins = MDF_OUTPUT_CLOCK_0,
                .Divider = 2,
            },
        },
        .SerialInterface = {
            .Activation = ENABLE,
            .Mode = MDF_SITF_LF_MASTER_SPI_MODE,
            .ClockSource = MDF_SITF_CCK0_SOURCE,
            .Threshold = 31,
        },
        .FilterBistream = MDF_BITSTREAM0_RISING,
    };
    TRY(HAL_MDF_Init(filter));
}

static void stop(MDF_HandleTypeDef *filter) {
    // The HAL starts nothing while DFLTACTIVE is set.
    while (filter->Instance->DFLTCR & MDF_DFLTCR_DFLTACTIVE)
        ;
}

static void listen(void) {
    MDF_FilterConfigTypeDef config = {
        .DataSource = MDF_DATA_SOURCE_BSMX,
        .CicMode = MDF_ONE_FILTER_SINC4,
        .DecimationRatio = 32,
        .AcquisitionMode = MDF_MODE_ASYNC_CONT,
        .FifoThreshold = MDF_FIFO_THRESHOLD_NOT_EMPTY,
        .DiscardSamples = 8,
    };
    TRY(HAL_MDF_AcqStart(&voice, &config));
    for (uint32_t i = 0; i < 16; i++) {
        TRY(HAL_MDF_PollForAcq(&voice, 10));
        TRY(HAL_MDF_GetAcqValue(&voice, &samples[i]));
    }
    TRY(HAL_MDF_AcqStop(&voice));
    stop(&voice);
    report_mean("adf");

    // Twice as much: a gain of 6 dB.
    config.Gain = 2;
    TRY(HAL_MDF_AcqStart_IT(&voice, &config));
    AWAIT(is_acquired);
    TRY(HAL_MDF_AcqStop_IT(&voice));
    stop(&voice);
    report_mean("adf");

    // RM0456 rev 7 table 405.
    config.DecimationRatio = 48;
    config.Gain = 4;
    config.HighPassFilter.Activation = ENABLE;
    config.HighPassFilter.CutOffFrequency = MDF_HPF_CUTOFF_0_0095FPCM;
    config.DiscardSamples = 0;
    config.SoundActivity = (MDF_SoundActivityTypeDef){
        .Activation = ENABLE,
        .Mode = MDF_SAD_SOUND_DETECTOR,
        .FrameSize = MDF_SAD_128_PCM_SAMPLES,
        .DataMemoryTransfer = MDF_SAD_NO_MEMORY_TRANSFER,
        .MinNoiseLevel = 0x25,
        .SignalNoiseThreshold = MDF_SAD_SIGNAL_NOISE_6DB,
    };
    TRY(HAL_MDF_AcqStart_IT(&voice, &config));
    say("quiet\n");
    HAL_Delay(15);
    EXPECT(!is_sound);
    say("ready\n");
    AWAIT(is_sound);
    TRY(HAL_MDF_AcqStop_IT(&voice));
    say("sound\n");
}

static void sense(void) {
    MDF_FilterConfigTypeDef config = {
        .DataSource = MDF_DATA_SOURCE_BSMX,
        .CicMode = MDF_TWO_FILTERS_MCIC_SINC3,
        .DecimationRatio = 64,
        .Gain = 4,
        .Integrator = {
            .Activation = ENABLE,
            .Value = 4,
            .OutputDivision = MDF_INTEGRATOR_OUTPUT_DIV_4,
        },
        .AcquisitionMode = MDF_MODE_SYNC_CONT,
        .FifoThreshold = MDF_FIFO_THRESHOLD_NOT_EMPTY,
        .DiscardSamples = 4,
        .Trigger = {.Source = MDF_FILTER_TRIG_TRGO, .Edge = MDF_FILTER_TRIG_FALLING_EDGE},
    };
    MDF_DmaConfigTypeDef target = {(uint32_t)samples, sizeof samples, DISABLE};
    setup_words(&receives, GPDMA1_Channel2, DMA_PERIPH_TO_MEMORY, GPDMA1_REQUEST_MDF1_FLT0);
    __HAL_LINKDMA(&motor, hdma, receives);
    TRY(HAL_MDF_AcqStart_DMA(&motor, &config, &target));
    TRY(HAL_MDF_GenerateTrgo(&motor));
    AWAIT(is_acquired);
    TRY(HAL_MDF_AcqStop_DMA(&motor));
    stop(&motor);
    report_mean("mdf");

    MDF_OldConfigTypeDef limits = {
        .OldCicMode = MDF_OLD_FILTER_SINC3,
        .OldDecimationRatio = 32,
        .HighThreshold = 1500,
        .LowThreshold = -32768,
        .OldEventConfig = MDF_OLD_SIGNAL_OUTSIDE_THRESHOLDS,
        .BreakSignal = MDF_NO_BREAK_SIGNAL,
    };
    TRY(HAL_MDF_OldStart_IT(&motor, &limits));
    HAL_Delay(1);
    EXPECT(!is_outside);
    say("inside\n");
    AWAIT(is_outside);
    say("outside\n");
}

int main(void) {
    start();
    start_clocks();
    HAL_NVIC_EnableIRQ(SAI1_IRQn);
    HAL_NVIC_EnableIRQ(ADF1_IRQn);
    HAL_NVIC_EnableIRQ(MDF1_FLT0_IRQn);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
    HAL_NVIC_EnableIRQ(GPDMA1_Channel2_IRQn);
    play();

    setup(GPIOB, GPIO_PIN_3 | GPIO_PIN_4, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF3_ADF1);
    setup(GPIOB, GPIO_PIN_8, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF5_MDF1);
    setup(GPIOB, GPIO_PIN_1, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF6_MDF1);
    start_filter(&voice);
    start_filter(&motor);
    // The microphones are ready after 10 ms.
    HAL_Delay(11);
    listen();
    sense();
    TRY(HAL_MDF_DeInit(&voice));
    TRY(HAL_MDF_DeInit(&motor));
    say("done\n");
    for (;;)
        ;
}
