/*
 * A USB device for the ATmega32U4 and the ATmega16U2, on a 16 MHz crystal.
 *
 * It answers the standard requests, and sends what it receives on the bulk
 * endpoint 3 back on the bulk endpoint 4, each byte plus one. After each packet
 * it offers the number of packets so far, two bytes, on the interrupt
 * endpoint 1.
 *
 * Endpoint 0 is handled by polling and the others by the endpoint interrupt.
 */
#include <avr/interrupt.h>
#include <avr/io.h>
#include <stdint.h>

#if defined(__AVR_ATmega32U4__)
#define EP0_SIZE 64
#define EP0_EPSIZE 3
#define BULK_SIZE 64
#define BULK_EPSIZE 3
#define PLL_FROM_16_MHZ (1 << PINDIV)
#else
/* 176 bytes of memory for all endpoints. */
#define EP0_SIZE 8
#define EP0_EPSIZE 0
#define BULK_SIZE 32
#define BULK_EPSIZE 2
#define PLL_FROM_16_MHZ (1 << PLLP0)
#endif

#define EP_COUNT 1
#define EP_OUT 3
#define EP_IN 4

#define CONTROL 0
#define BULK_OUT (2 << EPTYPE0)
#define BULK_IN (BULK_OUT | 1 << EPDIR)
#define INTERRUPT_IN (3 << EPTYPE0 | 1 << EPDIR)
#define TWO_BANKS (1 << EPBK0)

/* Clears flags of UEINTX by writing 0 to them. Bit 2, RXOUTI, is KILLBK on an IN
 * endpoint, which 1 sets. */
#define CLEAR(flags) (UEINTX = (uint8_t)~(flags))
#define CLEAR_IN(flags) (UEINTX = (uint8_t)~((flags) | 1 << RXOUTI))

static const uint8_t device_descriptor[] = {
    18, 1, 0x00, 0x02, 0xFF, 0, 0, EP0_SIZE,
    0x09, 0x12, 0x01, 0x00, /* pid.codes' identifiers for tests */
    0x00, 0x01, 1, 2, 0, 1,
};

static const uint8_t configuration_descriptor[] = {
    9, 2, 39, 0, 1, 1, 0, 0x80, 50,
    9, 4, 0, 0, 3, 0xFF, 0, 0, 0,
    7, 5, 0x80 | EP_COUNT, 3, 8, 0, 1,
    7, 5, EP_OUT, 2, BULK_SIZE, 0, 0,
    7, 5, 0x80 | EP_IN, 2, BULK_SIZE, 0, 0,
};

static const uint8_t languages[] = { 4, 3, 0x09, 0x04 };
static const uint8_t manufacturer[] = {
    18, 3, 'M', 0, 'i', 0, 'c', 0, 'r', 0, 'o', 0, 's', 0, 'i', 0, 'm', 0,
};
static const uint8_t product[] = {
    16, 3, 'A', 0, 'd', 0, 'd', 0, 's', 0, ' ', 0, '1', 0, '!', 0,
};
static const uint8_t *const strings[] = { languages, manufacturer, product };

struct request {
    uint8_t type;
    uint8_t request;
    uint16_t value;
    uint16_t index;
    uint16_t length;
};

static uint8_t configured;
static uint16_t packets;

static void activate(uint8_t n, uint8_t type, uint8_t size, uint8_t interrupts) {
    UENUM = n;
    UECONX = 1 << EPEN;
    UECFG0X = type;
    UECFG1X = size | 1 << ALLOC;
    UEIENX = interrupts;
}

/* Section 22.12.2's algorithm: the host can end the data stage early. */
static void send(const uint8_t *data, uint8_t count, uint16_t asked) {
    uint8_t ends_short = count < asked;
    uint8_t left = ends_short ? count : asked;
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

/* The status stage of a request without data. */
static void acknowledge(void) {
    CLEAR(1 << TXINI);
    while (!(UEINTX & 1 << TXINI))
        ;
}

static void stall(void) {
    UECONX = 1 << STALLRQ | 1 << EPEN;
}

static void get_descriptor(const struct request *r) {
    uint8_t index = r->value;
    switch (r->value >> 8) {
    case 1:
        send(device_descriptor, sizeof device_descriptor, r->length);
        break;
    case 2:
        send(configuration_descriptor, sizeof configuration_descriptor, r->length);
        break;
    case 3:
        if (index < 3) {
            send(strings[index], strings[index][0], r->length);
            break;
        }
        /* fall through */
    default:
        stall();
    }
}

/* CLEAR_FEATURE and SET_FEATURE of ENDPOINT_HALT. */
static void halt(uint8_t n, uint8_t set) {
    acknowledge();
    cli();
    UENUM = n;
    if (set) {
        UECONX = 1 << STALLRQ | 1 << EPEN;
    } else {
        /* Section 22.11: "set the STALLRQC bit and to reset the endpoint". */
        UECONX = 1 << STALLRQC | 1 << RSTDT | 1 << EPEN;
        UERST = 1 << n;
        UERST = 0;
    }
    UENUM = 0;
    sei();
}

static void answer(const struct request *r) {
    static uint8_t status[2];
    switch (r->type << 8 | r->request) {
    case 0x0005: /* SET_ADDRESS */
        UDADDR = r->value;
        acknowledge();
        UDADDR = r->value | 1 << ADDEN;
        break;
    case 0x8006:
        get_descriptor(r);
        break;
    case 0x8000: /* GET_STATUS of the device */
        send(status, 2, r->length);
        break;
    case 0x8008: /* GET_CONFIGURATION */
        send(&configured, 1, r->length);
        break;
    case 0x0009: /* SET_CONFIGURATION */
        configured = r->value;
        cli();
        if (configured) {
            activate(EP_COUNT, INTERRUPT_IN, 0, 0);
            activate(EP_OUT, BULK_OUT, BULK_EPSIZE << EPSIZE0 | TWO_BANKS, 1 << RXOUTE);
            activate(EP_IN, BULK_IN, BULK_EPSIZE << EPSIZE0 | TWO_BANKS, 0);
        }
        UENUM = 0;
        sei();
        acknowledge();
        break;
    case 0x0201:
        halt(r->index & 0x7F, 0);
        break;
    case 0x0203:
        halt(r->index & 0x7F, 1);
        break;
    default:
        stall();
    }
}

/* A packet has come: send it back once there is room, and count it. */
ISR(USB_COM_vect) {
    static uint8_t data[BULK_SIZE];
    uint8_t selected = UENUM;

    UENUM = EP_OUT;
    CLEAR(1 << RXOUTI);
    uint8_t count = UEBCLX;
    for (uint8_t i = 0; i < count; i++)
        data[i] = UEDATX + 1;
    CLEAR(1 << FIFOCON);
    packets++;

    UENUM = EP_IN;
    while (!(UEINTX & 1 << TXINI))
        ;
    CLEAR_IN(1 << TXINI);
    for (uint8_t i = 0; i < count; i++)
        UEDATX = data[i];
    CLEAR_IN(1 << FIFOCON);

    UENUM = EP_COUNT;
    if (UEINTX & 1 << TXINI) {
        CLEAR_IN(1 << TXINI);
        UEDATX = packets;
        UEDATX = packets >> 8;
        CLEAR_IN(1 << FIFOCON);
    }
    UENUM = selected;
}

int main(void) {
    /* The chips come with the clock divided by 8. */
    CLKPR = 1 << CLKPCE;
    CLKPR = 0;
#if defined(__AVR_ATmega32U4__)
    UHWCON = 1 << UVREGE;
#endif
    USBCON = 1 << USBE | 1 << FRZCLK;
    PLLCSR = PLL_FROM_16_MHZ | 1 << PLLE;
    while (!(PLLCSR & 1 << PLOCK))
        ;
#if defined(__AVR_ATmega32U4__)
    USBCON = 1 << USBE | 1 << OTGPADE;
#else
    USBCON = 1 << USBE;
#endif
    UDCON = 0;
    sei();

    for (;;) {
        if (UDINT & 1 << EORSTI) {
            UDINT = ~(1 << EORSTI) & 0x7D;
            configured = 0;
            activate(0, CONTROL, EP0_EPSIZE << EPSIZE0, 0);
        }
        if (UEINTX & 1 << RXSTPI) {
            struct request request;
            for (uint8_t i = 0; i < sizeof request; i++)
                ((uint8_t *)&request)[i] = UEDATX;
            CLEAR(1 << RXSTPI);
            answer(&request);
        }
    }
}
