/*
 * Measures what Atmel-7766J leaves open about the ATmega32U4's USB controller,
 * on a 16 MHz crystal. `usb-measure.py` runs it on a board and prints the
 * results.
 *
 * It is a full-speed USB device with these vendor requests:
 *
 *   0x40 1  run the measurement wValue, after the status stage
 *   0xC0 2  read the results: the bytes, or the log's entries of 8 bytes
 *   0x40 3  7 bytes of data, which it reads too early and then in time
 *   0x40 4  start the Arduino boot loader
 *
 * The log has an entry for each change of UDINT (but SOFI), UDCON, PLLCSR and
 * USBCON, with the time in steps of 4 us, as { uint16_t time, uint8_t high,
 * uint8_t mark, UDINT, UDCON, PLLCSR, USBCON }.
 */
#include <avr/boot.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>
#include <avr/wdt.h>
#include <stdint.h>
#include <util/delay.h>

#define EP0_SIZE 64
#define CLEAR(flags) (UEINTX = (uint8_t)~(flags))
/* Clears flags of UDINT, whose bits 7 and 1 are to stay 0. */
#define UDINT_CLEAR(flags) (UDINT = ~(flags) & 0x7D)
#define ON_16_MHZ (1 << PINDIV)

enum {
    /* Measured at once. */
    SIGNATURE_ROW = 1,
    FROZEN_REGISTERS = 2,
    KILLED_BANK = 3,
    VBUS_PAD_OFF = 5,
    /* Logged from the bus's next suspend. */
    HOST_RESUMES = 16,
    WAKE_WITH_SUSPI = 17,
    WAKE_WITHOUT_SUSPI = 18,
    WAKE_AS_ARDUINO = 19,
    WAKE_WHILE_FROZEN = 20,
    SLEEP_UNTIL_RESUME = 21,
    SLEEP_UNTIL_WATCHDOG = 22,
    /* Logged from now. */
    WAKE_WITHOUT_SUSPEND = 23,
    /* Logged from the bus's next suspend. */
    SLEEP_WITHOUT_PLL = 24,
    SLEEP_FROZEN_WITH_PLL = 25,
    SLEEP_UNFROZEN_WITHOUT_PLL = 26,
    EARLY_WAKE_UP = 27,
};

struct entry {
    uint16_t time;
    uint8_t high;
    uint8_t mark;
    uint8_t udint;
    uint8_t udcon;
    uint8_t pllcsr;
    uint8_t usbcon;
};

static const uint8_t device_descriptor[] = {
    18, 1, 0x00, 0x02, 0xFF, 0, 0, EP0_SIZE,
    0x09, 0x12, 0x01, 0x00, /* pid.codes' identifiers for tests */
    0x01, 0x32, 1, 2, 0, 1,
};
static const uint8_t configuration_descriptor[] = {
    9, 2, 39, 0, 1, 1, 0, 0xA0, 50,
    9, 4, 0, 0, 3, 0xFF, 0, 0, 0,
    7, 5, 0x81, 3, 8, 0, 10,
    7, 5, 0x03, 2, 64, 0, 0,
    7, 5, 0x84, 2, 64, 0, 0,
};
static const uint8_t languages[] = { 4, 3, 0x09, 0x04 };
static const uint8_t manufacturer[] = {
    18, 3, 'M', 0, 'i', 0, 'c', 0, 'r', 0, 'o', 0, 's', 0, 'i', 0, 'm', 0,
};
static const uint8_t product[] = {
    16, 3, 'M', 0, 'e', 0, 'a', 0, 's', 0, 'u', 0, 'r', 0, 'e', 0,
};
static const uint8_t *const strings[] = { languages, manufacturer, product };

struct request {
    uint8_t type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;
};

#define ENTRIES 80
static union {
    uint8_t bytes[ENTRIES * sizeof(struct entry)];
    struct entry log[ENTRIES];
} results;
static uint16_t results_length;
static uint8_t logging;
static uint8_t entries;
static uint8_t high;
static uint8_t mark;
static uint8_t waiting; /* the measurement that starts at a suspend */
static uint8_t configured;
static volatile uint8_t watchdog_woke;
static uint8_t control_at_reset; /* UEINTX of endpoint 0 once configured */

static void put(uint8_t value) {
    if (results_length < sizeof results.bytes)
        results.bytes[results_length++] = value;
}

/* Add an entry if a register has changed since the last one. */
static void watch(void) {
    struct entry now;
    if (TIFR1 & 1 << TOV1) {
        TIFR1 = 1 << TOV1;
        high++;
    }
    if (!logging || entries == ENTRIES)
        return;
    now.udint = UDINT & ~(1 << SOFI);
    now.udcon = UDCON;
    now.pllcsr = PLLCSR;
    now.usbcon = USBCON;
    now.mark = mark;
    now.time = TCNT1;
    now.high = high;
    if (TIFR1 & 1 << TOV1 && now.time < 0x8000)
        now.high++;
    if (entries) {
        const struct entry *last = &results.log[entries - 1];
        if (last->udint == now.udint && last->udcon == now.udcon && last->mark == now.mark
            && last->pllcsr == now.pllcsr && last->usbcon == now.usbcon)
            return;
    }
    results.log[entries++] = now;
    results_length = entries * sizeof now;
}

/* Watch for `ms` milliseconds. */
static void watch_for(uint8_t ms) {
    uint16_t from = TCNT1;
    while ((uint16_t)(TCNT1 - from) < ms * 250U)
        watch();
}

/* The log's next entries are from step `n` on. */
static void step(uint8_t n) {
    mark = n;
    watch();
}

static void activate(uint8_t n, uint8_t type, uint8_t size) {
    UENUM = n;
    UECONX = 1 << EPEN;
    UECFG0X = type;
    UECFG1X = size | 1 << ALLOC;
}

static void interface(void) {
    for (uint8_t n = 4; n; n--) {
        UENUM = n;
        UECONX = 0;
        UECFG1X = 0;
    }
    activate(1, 0xC1, 0);
    activate(3, 0x80, 3 << EPSIZE0 | 1 << EPBK0);
    activate(4, 0x81, 3 << EPSIZE0 | 1 << EPBK0);
    UENUM = 0;
}

static void send(const uint8_t *data, uint16_t count, uint16_t asked) {
    uint8_t ends_short = count < asked;
    uint16_t left = ends_short ? count : asked;
    uint8_t packet;
    do {
        while (!(UEINTX & (1 << TXINI | 1 << RXOUTI)))
            ;
        if (UEINTX & 1 << RXOUTI)
            break;
        packet = left < EP0_SIZE ? left : EP0_SIZE;
        left -= packet;
        for (uint8_t i = 0; i < packet; i++)
            UEDATX = *data++;
        CLEAR(1 << TXINI);
    } while (left || (ends_short && packet == EP0_SIZE));
    while (!(UEINTX & 1 << RXOUTI))
        ;
    CLEAR(1 << RXOUTI);
}

static void acknowledge(void) {
    CLEAR(1 << TXINI);
    while (!(UEINTX & 1 << TXINI))
        ;
}

static void stall(void) {
    UECONX = 1 << STALLRQ | 1 << EPEN;
}

/* Wait until 50 us after a start-of-frame packet, when the bus is idle, or for
 * 2 ms if the host sends none. */
static void idle_wait(void) {
    uint16_t from = TCNT1;
    UDINT_CLEAR(1 << SOFI);
    while (!(UDINT & 1 << SOFI) && (uint16_t)(TCNT1 - from) < 500)
        ;
    _delay_us(50);
}

/* The signature row's first 64 bytes, by section 27.8.10 (SIGRD). */
static void signature_row(void) {
    for (uint8_t i = 0; i < 64; i++)
        put(boot_signature_byte_get(i));
}

/* UENUM and the registers of the endpoint it selects with FRZCLK set. */
static void frozen_registers(void) {
    put(control_at_reset);
    idle_wait();
    UENUM = 4;
    put(UENUM);
    put(UEINTX);
    USBCON |= 1 << FRZCLK;
    put(UENUM);
    put(UEINTX);
    for (uint8_t i = 0; i < 2; i++) {
        UENUM = i ? 3 : 1;
        put(UENUM);
        put(UECFG0X);
        put(UECFG1X);
        put(UECONX);
        put(UEINTX);
    }
    USBCON &= ~(1 << FRZCLK);
    put(UENUM);
    put(UECFG0X);
    put(UEINTX);
    UENUM = 0;
}

static void bank_put(void) {
    put(UEINTX);
    put(UESTA0X);
    put(UESTA1X);
    put(UEBCLX);
}

/* KILLBK on endpoint 4, which has two banks. */
static void killed_bank(void) {
    /* Nothing written, and 0xFE as Arduino's core writes it. */
    interface();
    UENUM = 4;
    bank_put();
    UEINTX = 0xFE;
    bank_put();
    _delay_us(100);
    bank_put();
    /* Three bytes written, and the bank not sent. */
    interface();
    UENUM = 4;
    for (uint8_t i = 0; i < 3; i++)
        UEDATX = i;
    bank_put();
    UEINTX = 0xFF;
    bank_put();
    _delay_us(100);
    bank_put();
    /* One bank ready to send, which the host does not ask for. */
    interface();
    UENUM = 4;
    CLEAR(1 << TXINI | 1 << RXOUTI);
    for (uint8_t i = 0; i < 3; i++)
        UEDATX = i;
    CLEAR(1 << FIFOCON | 1 << RXOUTI);
    bank_put();
    UEINTX = 0xFF;
    bank_put();
    _delay_us(100);
    bank_put();
    interface();
}

static void vbus_put(void) {
    put(USBSTA);
    put(USBINT);
}

/* USBSTA and USBINT as OTGPADE turns the VBUS pad off and on again. */
static void vbus_pad_off(void) {
    USBINT = 0;
    vbus_put();
    USBCON &= ~(1 << OTGPADE);
    vbus_put();
    _delay_ms(1);
    vbus_put();
    USBINT = 0;
    vbus_put();
    USBCON |= 1 << OTGPADE;
    vbus_put();
    _delay_ms(1);
    vbus_put();
    USBINT = 0;
}

/* The data stage's bytes, read before there are any and again after. */
static void early_read(void) {
    results_length = 0;
    /* Two more bytes than the SETUP packet has. */
    put(UEBCLX);
    put(UEDATX);
    put(UEDATX);
    put(UEBCLX);
    put(UEINTX);
    CLEAR(1 << RXSTPI);
    put(UEINTX);
    put(UEBCLX);
    for (uint8_t i = 0; i < 7; i++)
        put(UEDATX);
    put(UEINTX);
    put(UEBCLX);
    while (!(UEINTX & 1 << RXOUTI))
        ;
    put(UEINTX);
    put(UEBCLX);
    for (uint8_t i = 0; i < 9; i++)
        put(UEDATX);
    put(UEBCLX);
    CLEAR(1 << RXOUTI);
    acknowledge();
}

/* USB_ClockEnable of Arduino's core, in the same order. */
static void arduino_clock_enable(void) {
    UHWCON |= 1 << UVREGE;
    USBCON = 1 << USBE | 1 << FRZCLK;
    step(3);
    PLLCSR |= ON_16_MHZ;
    PLLCSR |= 1 << PLLE;
    while (!(PLLCSR & 1 << PLOCK))
        ;
    watch_for(1);
    USBCON = (USBCON & ~(1 << FRZCLK)) | 1 << OTGPADE;
    UDCON &= ~(1 << RSTCPU | 1 << LSM | 1 << RMWKUP | 1 << DETACH);
    step(4);
}

ISR(USB_GEN_vect) {
    UDIEN = 0;
}

ISR(WDT_vect) {
    wdt_disable();
    watchdog_woke = 1;
}

/* Restart the PLL, for at most 100 ms. */
static void pll_restart(void) {
    USBCON |= 1 << FRZCLK;
    PLLCSR = ON_16_MHZ;
    PLLCSR = ON_16_MHZ | 1 << PLLE;
    for (uint8_t i = 0; i < 100 && !(PLLCSR & 1 << PLOCK); i++)
        watch_for(1);
    USBCON &= ~(1 << FRZCLK);
}

/* Sleep in power-down mode until the watchdog's interrupt after `timeout`, or
 * the bus's if it is enabled, and get back on the bus. Step 5 is a wake-up by
 * the bus and 6 one by the watchdog. In step 7 the PLL has not locked within
 * 100 ms and is restarted, and in step 8 the host has not been heard for 3 s
 * and the device attaches anew. */
static void power_down(uint8_t timeout) {
    watchdog_woke = 0;
    wdt_reset();
    WDTCSR = 1 << WDCE | 1 << WDE;
    WDTCSR = 1 << WDIE | (timeout & 8 ? 1 << WDP3 : 0) | (timeout & 7);
    set_sleep_mode(SLEEP_MODE_PWR_DOWN);
    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
    cli();
    wdt_disable();
    step(watchdog_woke ? 6 : 5);
    if (!(PLLCSR & 1 << PLLE))
        pll_restart();
    if (PLLCSR & 1 << PLOCK)
        USBCON &= ~(1 << FRZCLK);
    watch_for(100);
    if (!(PLLCSR & 1 << PLOCK)) {
        step(7);
        pll_restart();
    }
    UDINT_CLEAR(1 << SOFI);
    for (uint8_t i = 0; i < 30; i++) {
        watch_for(100);
        if (UDINT & 1 << SOFI)
            return;
    }
    UDCON = 1 << DETACH;
    step(8);
    watch_for(200);
    UDCON = 0;
}

/* The bus is suspended: do what `waiting` says. Step 1 is the suspend, 2 to 4
 * lead to step 5, the wake-up. */
static void suspended(void) {
    uint8_t measurement = waiting;
    waiting = 0;
    step(1);
    watch_for(50);
    switch (measurement) {
    case WAKE_WITH_SUSPI:
        break;
    case WAKE_WITHOUT_SUSPI:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        step(2);
        watch_for(50);
        break;
    case WAKE_AS_ARDUINO:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        step(2);
        watch_for(50);
        arduino_clock_enable();
        break;
    case WAKE_WHILE_FROZEN:
        USBCON |= 1 << FRZCLK;
        step(2);
        watch_for(50);
        UDCON |= 1 << RMWKUP;
        step(5);
        watch_for(50);
        USBCON &= ~(1 << FRZCLK);
        step(6);
        return;
    case SLEEP_UNTIL_RESUME:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        step(2);
        UDIEN = 1 << WAKEUPE;
        power_down(WDTO_2S);
        return;
    case SLEEP_WITHOUT_PLL:
        /* Section 22.10: freeze the clock, then stop the PLL. */
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        UDIEN = 1 << WAKEUPE;
        USBCON |= 1 << FRZCLK;
        PLLCSR = ON_16_MHZ;
        step(2);
        power_down(WDTO_2S);
        return;
    case SLEEP_FROZEN_WITH_PLL:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        UDIEN = 1 << WAKEUPE;
        USBCON |= 1 << FRZCLK;
        step(2);
        power_down(WDTO_2S);
        return;
    case SLEEP_UNFROZEN_WITHOUT_PLL:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        UDIEN = 1 << WAKEUPE;
        PLLCSR = ON_16_MHZ;
        step(2);
        power_down(WDTO_2S);
        return;
    case SLEEP_UNTIL_WATCHDOG:
        UDINT_CLEAR(1 << SUSPI | 1 << WAKEUPI);
        step(2);
        power_down(WDTO_120MS);
        return;
    default:
        return;
    }
    UDCON |= 1 << RMWKUP;
    step(5);
}

static void start(uint8_t measurement) {
    logging = 0;
    results_length = 0;
    entries = 0;
    waiting = 0;
    switch (measurement) {
    case SIGNATURE_ROW:
        signature_row();
        return;
    case FROZEN_REGISTERS:
        frozen_registers();
        return;
    case KILLED_BANK:
        killed_bank();
        return;
    case VBUS_PAD_OFF:
        vbus_pad_off();
        return;
    }
    UDINT = 0;
    TCNT1 = 0;
    high = 0;
    TIFR1 = 1 << TOV1;
    logging = 1;
    mark = 0;
    watch();
    if (measurement == WAKE_WITHOUT_SUSPEND) {
        UDCON |= 1 << RMWKUP;
        step(5);
        return;
    }
    if (measurement == EARLY_WAKE_UP) {
        UDCON |= 1 << RMWKUP;
        step(5);
    }
    waiting = measurement;
}

/* Reset the chip into the boot loader, as Arduino's core does. */
static void boot_loader_start(void) {
    UDCON = 1 << DETACH;
    _delay_ms(20);
    *(volatile uint16_t *)0x0800 = 0x7777;
    wdt_enable(WDTO_120MS);
    for (;;)
        ;
}

static void answer(const struct request *r) {
    uint8_t index = r->value;
    switch (r->type << 8 | r->request) {
    case 0x0005: /* SET_ADDRESS */
        UDADDR = r->value;
        acknowledge();
        UDADDR = r->value | 1 << ADDEN;
        break;
    case 0x8006: /* GET_DESCRIPTOR */
        if (r->value >> 8 == 1)
            send(device_descriptor, sizeof device_descriptor, r->length);
        else if (r->value >> 8 == 2)
            send(configuration_descriptor, sizeof configuration_descriptor, r->length);
        else if (r->value >> 8 == 3 && index < 3)
            send(strings[index], strings[index][0], r->length);
        else
            stall();
        break;
    case 0x0001: /* CLEAR_FEATURE and SET_FEATURE of DEVICE_REMOTE_WAKEUP */
    case 0x0003:
        acknowledge();
        break;
    case 0x8000: { /* GET_STATUS of the device */
        static const uint8_t status[2];
        send(status, 2, r->length);
        break;
    }
    case 0x8008: /* GET_CONFIGURATION */
        send(&configured, 1, r->length);
        break;
    case 0x0009: /* SET_CONFIGURATION */
        configured = r->value;
        if (configured)
            interface();
        acknowledge();
        break;
    case 0x4001:
        acknowledge();
        start(r->value);
        break;
    case (int)0xC002:
        logging = 0;
        send(results.bytes, results_length, r->length);
        break;
    case 0x4004:
        acknowledge();
        boot_loader_start();
        break;
    default:
        stall();
    }
}

int main(void) {
    /* The boot loader may have left the watchdog and USB on. */
    cli();
    MCUSR = 0;
    wdt_disable();
    CLKPR = 1 << CLKPCE;
    CLKPR = 0;
    USBCON = 0;
    PLLCSR = 0;
    _delay_ms(300);

    TCCR1A = 0;
    TCCR1B = 1 << CS11 | 1 << CS10;
    UHWCON = 1 << UVREGE;
    USBCON = 1 << USBE | 1 << FRZCLK;
    PLLCSR = ON_16_MHZ | 1 << PLLE;
    while (!(PLLCSR & 1 << PLOCK))
        ;
    USBCON = 1 << USBE | 1 << OTGPADE;
    UDIEN = 0;
    UDCON = 0;

    for (;;) {
        watch();
        if (UDINT & 1 << EORSTI) {
            UDINT_CLEAR(1 << EORSTI);
            configured = 0;
            activate(0, 0, 3 << EPSIZE0);
            control_at_reset = UEINTX;
        }
        if (waiting && UDINT & 1 << SUSPI)
            suspended();
        if (UEINTX & 1 << RXSTPI) {
            struct request request;
            for (uint8_t i = 0; i < sizeof request; i++)
                ((uint8_t *)&request)[i] = UEDATX;
            if (request.type == 0x40 && request.request == 3) {
                logging = 0;
                early_read();
            } else {
                CLEAR(1 << RXSTPI);
                answer(&request);
            }
        }
    }
}
