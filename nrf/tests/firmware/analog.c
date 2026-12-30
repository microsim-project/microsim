/* The SAADC measures the voltage on A0 of the header and the supply, once, and
 * then A0 sixteen times at 10 kHz, into two buffers. UARTE0 prints the
 * millivolts. PWM0 then has the LED on for that part of the time that A0 is of
 * the supply. */

#include <nrfx_pwm.h>
#include <nrfx_saadc.h>

#include "print.h"

static nrfx_pwm_t pwm = NRFX_PWM_INSTANCE(NRF_PWM0);

static volatile bool calibrated, converted, finished;
static nrf_saadc_value_t once[2], buffers[2][8];
static unsigned next;

static void saadc_event(nrfx_saadc_evt_t const *event) {
    switch (event->type) {
    case NRFX_SAADC_EVT_CALIBRATEDONE:
        calibrated = true;
        break;
    case NRFX_SAADC_EVT_DONE:
        converted = true;
        break;
    case NRFX_SAADC_EVT_READY:
        break;
    case NRFX_SAADC_EVT_BUF_REQ:
        if (next < 2) {
            CHECK(nrfx_saadc_buffer_set(buffers[next++], 8));
        }
        break;
    case NRFX_SAADC_EVT_FINISHED:
        finished = true;
        break;
    default:
        __BKPT(2);
    }
}

static void wait(volatile bool *event) {
    while (!*event) {
        __WFE();
    }
    *event = false;
}

/* The millivolts of the sum of `count` results of 12 bits, with a full scale of
 * 0.6 V times 6. */
static uint32_t millivolts(uint32_t sum, unsigned count) {
    return (sum * 3600 / count + 2048) / 4096;
}

static void millivolts_print(uint32_t value) {
    static char line[12];
    char *end = decimal(line, value);
    *end++ = '\r';
    *end++ = '\n';
    print(line, end);
}

int main(void) {
    nrf_gpio_pin_set(LED);
    nrf_gpio_cfg_output(LED);
    print_init();

    nrfx_saadc_channel_t channels[] = {
        NRFX_SAADC_DEFAULT_CHANNEL_SE(NRFX_ANALOG_EXTERNAL_AIN0, 0),
        NRFX_SAADC_DEFAULT_CHANNEL_SE(NRFX_ANALOG_INTERNAL_VDD, 1),
    };
    channels[0].channel_config.gain = NRF_SAADC_GAIN1_6;
    channels[1].channel_config.gain = NRF_SAADC_GAIN1_6;
    CHECK(nrfx_saadc_init(NRFX_SAADC_DEFAULT_CONFIG_IRQ_PRIORITY));
    CHECK(nrfx_saadc_channels_config(channels, 2));
    CHECK(nrfx_saadc_offset_calibrate(saadc_event));
    wait(&calibrated);

    CHECK(nrfx_saadc_simple_mode_set(3, NRF_SAADC_RESOLUTION_12BIT, NRF_SAADC_OVERSAMPLE_DISABLED,
                                     saadc_event));
    CHECK(nrfx_saadc_buffer_set(once, 2));
    CHECK(nrfx_saadc_mode_trigger());
    wait(&converted);
    uint32_t supply = millivolts(once[1], 1);
    millivolts_print(millivolts(once[0], 1));
    millivolts_print(supply);

    nrfx_saadc_adv_config_t config = NRFX_SAADC_DEFAULT_ADV_CONFIG;
    config.internal_timer_cc = 1600;
    config.start_on_end = true;
    CHECK(nrfx_saadc_advanced_mode_set(1, NRF_SAADC_RESOLUTION_12BIT, &config, saadc_event));
    CHECK(nrfx_saadc_buffer_set(buffers[next++], 8));
    CHECK(nrfx_saadc_mode_trigger());
    wait(&finished);
    uint32_t sum = 0;
    for (unsigned n = 0; n < 16; n++) {
        sum += buffers[n / 8][n % 8];
    }
    uint32_t input = millivolts(sum, 16);
    millivolts_print(input);

    nrfx_pwm_config_t pwm_config =
        NRFX_PWM_DEFAULT_CONFIG(LED, NRF_PWM_PIN_NOT_CONNECTED, NRF_PWM_PIN_NOT_CONNECTED,
                                NRF_PWM_PIN_NOT_CONNECTED);
    pwm_config.pin_inverted[0] = true;
    CHECK(nrfx_pwm_init(&pwm, &pwm_config, NULL, NULL));
    /* With bit 15 the output is high from the start of the period. */
    static nrf_pwm_values_common_t duty[1];
    duty[0] = 1000 * input / supply;
    nrf_pwm_sequence_t sequence = {
        .values = {.p_common = duty}, .length = 1, .repeats = 0, .end_delay = 0};
    CHECK(nrfx_pwm_simple_playback(&pwm, &sequence, 2, NRFX_PWM_FLAG_LOOP));
    while (true) {
        __WFE();
    }
}
