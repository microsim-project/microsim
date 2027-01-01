// Uses the PIO blocks and the DMA: two channels move words through a state
// machine, a pair of neighbouring blocks that start together answer each other
// on GPIO2 and GPIO3, and PIO2 counts the edges of GPIO2. Prints what came of it
// on UART0.
#include <stdio.h>

#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/pio.h"
#include "pico/stdlib.h"

#include "blocks.pio.h"

#define WORDS 64
#define ASKS 2
#define ANSWERS 3

static uint32_t sent[WORDS], received[WORDS];
static volatile int completions;
static int from_pio;

static void dma_done(void) {
    dma_irqn_acknowledge_channel(2, from_pio);
    completions++;
}

static void words_reverse(void) {
    PIO pio = pio0;
    uint sm = pio_claim_unused_sm(pio, true);
    uint offset = pio_add_program(pio, &reverse_program);
    pio_sm_config config = reverse_program_get_default_config(offset);
    pio_sm_init(pio, sm, offset, &config);
    pio_sm_set_enabled(pio, sm, true);

    int to_pio = dma_claim_unused_channel(true);
    from_pio = dma_claim_unused_channel(true);
    dma_channel_config out = dma_channel_get_default_config(to_pio);
    channel_config_set_dreq(&out, pio_get_dreq(pio, sm, true));
    dma_channel_config in = dma_channel_get_default_config(from_pio);
    channel_config_set_dreq(&in, pio_get_dreq(pio, sm, false));
    channel_config_set_read_increment(&in, false);
    channel_config_set_write_increment(&in, true);

    dma_irqn_set_channel_enabled(2, from_pio, true);
    irq_set_exclusive_handler(DMA_IRQ_2, dma_done);
    irq_set_enabled(DMA_IRQ_2, true);
    for (int i = 0; i < WORDS; i++) sent[i] = i * 0x01000193u;
    dma_channel_configure(from_pio, &in, received, &pio->rxf[sm], WORDS, true);
    dma_channel_configure(to_pio, &out, &pio->txf[sm], sent, WORDS, true);
    while (!completions) tight_loop_contents();

    int right = 0;
    for (int i = 0; i < WORDS; i++) {
        uint32_t reversed = 0;
        for (int bit = 0; bit < 32; bit++) reversed |= (sent[i] >> bit & 1) << (31 - bit);
        right += received[i] == reversed;
    }
    printf("reversed %d of %d, %d interrupt\n", right, WORDS, completions);
    pio_sm_set_enabled(pio, sm, false);
    pio_remove_program_and_unclaim_sm(&reverse_program, pio, sm, offset);
}

static void blocks_answer(void) {
    uint asks = pio_add_program(pio0, &ask_program);
    pio_sm_config config = ask_program_get_default_config(asks);
    sm_config_set_set_pin_base(&config, ASKS);
    sm_config_set_clkdiv_int_frac(&config, 10, 0);
    pio_gpio_init(pio0, ASKS);
    pio_sm_init(pio0, 0, asks, &config);

    uint answers = pio_add_program(pio1, &answer_program);
    config = answer_program_get_default_config(answers);
    sm_config_set_set_pin_base(&config, ANSWERS);
    sm_config_set_clkdiv_int_frac(&config, 10, 0);
    pio_gpio_init(pio1, ANSWERS);
    pio_sm_init(pio1, 0, answers, &config);

    uint counts = pio_add_program(pio2, &count_program);
    config = count_program_get_default_config(counts);
    sm_config_set_jmp_pin(&config, ASKS);
    pio_sm_init(pio2, 0, counts, &config);
    pio_sm_exec(pio2, 0, pio_encode_mov_not(pio_x, pio_null));
    pio_sm_set_enabled(pio2, 0, true);

    // PIO0 and the block after it.
    pio_enable_sm_multi_mask_in_sync(pio0, 0, 1, 1);
    while (pio2->rxf_putget[0][0] < 100) tight_loop_contents();
    pio_set_sm_multi_mask_enabled(pio0, 0, 1, 1, false);
    printf("counted 100 edges\n");
}

int main(void) {
    stdio_init_all();
    words_reverse();
    blocks_answer();
    printf("done\n");
    while (true) sleep_ms(1000);
}
