// Differential test program. The same source is compiled for the host and for
// each CPU core; all must produce the same result bytes. Rebuild the expected
// results with `build.sh` next to this file.
//
// Two macros are for targets that are not named below: RESULTS_ADDRESS is where
// the results go, and NO_FLOAT leaves out the last two groups, which are of
// floats.
//
// Each test group folds its values into a 32-bit hash and stores it in the
// result buffer, so a mismatch points at a group.
#include <stdint.h>
#include <string.h>

#ifdef __AVR__
#include <avr/io.h>
#include <avr/pgmspace.h>
// A fixed RAM address the emulator test reads back. It lies between the
// program's small data area and the stack: 0x0600 on the ATmega328P and
// 0x0200 on the ATmega168P. In the 512 bytes of the ATtiny84A and 85 it is
// 0x0100.
#if RAMEND < 0x0300
#define RESULTS ((volatile uint8_t *)(RAMEND - 0x15F))
#else
#define RESULTS ((volatile uint8_t *)(RAMEND - 0x2FF))
#endif
#elif defined(__ARM_ARCH)
// The start of RAM, which the linker script keeps free for this.
#define RESULTS ((volatile uint8_t *)0x20000000)
#define PROGMEM
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#elif defined(RESULTS_ADDRESS)
#define RESULTS ((volatile uint8_t *)(RESULTS_ADDRESS))
#define PROGMEM
#define pgm_read_byte(p) (*(const uint8_t *)(p))
#else
#define HOST
#include <stdio.h>
#define PROGMEM
#define pgm_read_byte(p) (*(const uint8_t *)(p))
static uint8_t results_buffer[256];
#define RESULTS results_buffer
#endif

#define GROUPS 12

static uint32_t rng_state = 0x12345678;
static uint32_t rng(void) {
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 17;
    rng_state ^= rng_state << 5;
    return rng_state;
}

static uint32_t hash;
static void mix(uint32_t value) {
    for (uint8_t i = 0; i < 4; i++) {
        hash ^= (uint8_t)(value >> (8 * i));
        hash *= 16777619u;
    }
}
static void mix64(uint64_t value) {
    mix((uint32_t)value);
    mix((uint32_t)(value >> 32));
}

static uint8_t group;
static void finish_group(void) {
    for (uint8_t i = 0; i < 4; i++) RESULTS[group * 4 + i] = (uint8_t)(hash >> (8 * i));
    group++;
    hash = 2166136261u;
}

static void test_int8(void) {
    for (uint16_t i = 0; i < 300; i++) {
        uint32_t r = rng();
        uint8_t a = (uint8_t)r, b = (uint8_t)(r >> 8);
        int8_t sa = (int8_t)a, sb = (int8_t)b;
        mix((uint8_t)(a + b));
        mix((uint8_t)(a - b));
        mix((uint8_t)(a * b));
        mix((uint16_t)((uint16_t)a * b));
        mix((uint16_t)((int16_t)sa * sb));
        mix((uint8_t)(a >> (b & 7)));
        mix((uint8_t)(a << (b & 7)));
        mix((uint8_t)(sa >> (b & 7)));
        mix((a < b) | (sa < sb) << 1 | (a == b) << 2 | (sa >= sb) << 3);
        if (b) {
            mix((uint8_t)(a / b));
            mix((uint8_t)(a % b));
            mix((uint8_t)(sa / sb));
            mix((uint8_t)(sa % sb));
        }
    }
}

static void test_int16(void) {
    for (uint16_t i = 0; i < 300; i++) {
        uint32_t r = rng();
        uint16_t a = (uint16_t)r, b = (uint16_t)(r >> 16);
        int16_t sa = (int16_t)a, sb = (int16_t)b;
        mix((uint16_t)(a + b));
        mix((uint16_t)(a - b));
        mix((uint16_t)(a * b));
        mix((uint32_t)a * b);
        mix((uint32_t)((int32_t)sa * sb));
        mix((uint16_t)(a >> (b & 15)));
        mix((uint16_t)(a << (b & 15)));
        mix((uint16_t)(sa >> (b & 15)));
        mix((a < b) | (sa < sb) << 1 | (a == b) << 2 | (sa >= sb) << 3);
        if (b) {
            mix((uint16_t)(a / b));
            mix((uint16_t)(a % b));
            mix((uint16_t)(sa / sb));
            mix((uint16_t)(sa % sb));
        }
    }
}

static void test_int32(void) {
    for (uint16_t i = 0; i < 200; i++) {
        uint32_t a = rng(), b = rng();
        if (i & 1) b >>= (a & 31);
        int32_t sa = (int32_t)a, sb = (int32_t)b;
        mix(a + b);
        mix(a - b);
        mix(a * b);
        mix(a >> (b & 31));
        mix(a << (b & 31));
        mix((uint32_t)(sa >> (b & 31)));
        mix((a < b) | (sa < sb) << 1 | (a == b) << 2 | (sa >= sb) << 3);
        mix(a & b);
        mix(a | b);
        mix(a ^ ~b);
        if (b) {
            mix(a / b);
            mix(a % b);
            if (!(a == 0x80000000u && b == 0xFFFFFFFFu)) {
                mix((uint32_t)(sa / sb));
                mix((uint32_t)(sa % sb));
            }
        }
    }
}

// An arithmetic shift of 64 bits to the right. SDCC 4.6.0's own is wrong on the
// STM8, where ucsim gets the same wrong results.
#ifdef __SDCC
#define SHIFT_SIGNED(value, by) ((value) >> 63 ? ~(~(value) >> (by)) : (value) >> (by))
#else
#define SHIFT_SIGNED(value, by) ((uint64_t)((int64_t)(value) >> (by)))
#endif

static void test_int64(void) {
    for (uint16_t i = 0; i < 60; i++) {
        uint64_t a = ((uint64_t)rng() << 32) | rng();
        uint64_t b = ((uint64_t)rng() << 32) | rng();
        if (i & 1) b >>= (a & 63);
        mix64(a + b);
        mix64(a - b);
        mix64(a * b);
        mix64(a >> (b & 63));
        mix64(a << (b & 63));
        mix64(SHIFT_SIGNED(a, b & 63));
        mix((a < b) | ((int64_t)a < (int64_t)b) << 1);
        if (b) {
            mix64(a / b);
            mix64(a % b);
        }
    }
}

static uint16_t crc16(const uint8_t *data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= (uint16_t)*data++ << 8;
        for (uint8_t i = 0; i < 8; i++) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : crc << 1;
    }
    return crc;
}

static uint32_t crc32(const uint8_t *data, uint16_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    while (len--) {
        crc ^= *data++;
        for (uint8_t i = 0; i < 8; i++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
    }
    return ~crc;
}

static uint8_t buffer[96];

static void test_crc(void) {
    for (uint8_t i = 0; i < sizeof buffer; i++) buffer[i] = (uint8_t)rng();
    mix(crc16(buffer, sizeof buffer));
    mix(crc32(buffer, sizeof buffer));
    mix(crc32(buffer + 1, 17));
}

static void test_sort(void) {
    int16_t values[40];
    for (uint8_t i = 0; i < 40; i++) values[i] = (int16_t)rng();
    for (uint8_t i = 1; i < 40; i++) {
        int16_t key = values[i];
        int8_t j = (int8_t)(i - 1);
        while (j >= 0 && values[j] > key) {
            values[j + 1] = values[j];
            j--;
        }
        values[j + 1] = key;
    }
    for (uint8_t i = 0; i < 40; i++) mix((uint16_t)values[i]);
}

static void test_memory(void) {
    uint8_t copy[96];
    memcpy(copy, buffer, sizeof copy);
    memmove(copy + 5, copy, 60);
    memset(copy + 70, 0xA5, 11);
    for (uint8_t i = 0; i < sizeof copy; i++) mix(copy[i]);
    mix((uint32_t)(memcmp(copy, buffer, 5) == 0));
    char text[24];
    strcpy(text, "microsim");
    strcat(text, " avr");
    mix((uint32_t)strlen(text));
    mix((uint32_t)(strcmp(text, "microsim avr") == 0));
    for (uint8_t i = 0; text[i]; i++) mix((uint8_t)text[i]);
}

static const uint8_t table[] PROGMEM = {3, 1, 4, 1, 5, 9, 2, 6, 5, 3, 5, 8, 9, 7, 9, 3, 2, 3, 8, 4, 6};

static void test_progmem(void) {
    for (uint8_t i = 0; i < sizeof table; i++) mix(pgm_read_byte(&table[i]));
}

static uint16_t op_add(uint16_t a, uint16_t b) { return a + b; }
static uint16_t op_xor(uint16_t a, uint16_t b) { return a ^ b; }
static uint16_t op_rot(uint16_t a, uint16_t b) { return (uint16_t)(a << 3 | a >> 13) + b; }
static uint16_t op_mul(uint16_t a, uint16_t b) { return a * (b | 1); }
static uint16_t (*const operations[])(uint16_t, uint16_t) = {op_add, op_xor, op_rot, op_mul};

static uint16_t classify(uint8_t value) {
    switch (value & 15) {
        case 0: return 11;
        case 1: return 222;
        case 2: return 3;
        case 3: return 4444;
        case 4: return 55;
        case 5: return 6;
        case 6: return 777;
        case 7: return 8;
        case 8: return 99;
        case 9: return 1010;
        case 10: return 11;
        case 11: return 1212;
        case 12: return 13;
        default: return value;
    }
}

static uint16_t fib(uint8_t n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }

static void test_control_flow(void) {
    uint16_t acc = 1;
    for (uint8_t i = 0; i < 200; i++) {
        uint32_t r = rng();
        acc = operations[r & 3](acc, (uint16_t)(r >> 8));
        acc += classify((uint8_t)(r >> 24));
        mix(acc);
    }
    mix(fib(15));
}

static void test_bits(void) {
    for (uint8_t i = 0; i < 200; i++) {
        uint32_t r = rng();
        uint8_t a = (uint8_t)r, n = (uint8_t)(r >> 8) & 7;
        uint8_t bits = 0;
        for (uint8_t v = a; v; v &= v - 1) bits++;
        mix(bits);
        mix((uint8_t)(a << 4 | a >> 4));
        mix((uint8_t)(a | 1 << n));
        mix((uint8_t)(a & ~(1 << n)));
        mix((a >> n) & 1 ? 100 : 200);
        mix((uint8_t)-a);
        mix((uint8_t)~a);
        mix((uint16_t)(-(int16_t)a));
    }
}

#ifndef NO_FLOAT
static void mix_float(float value) {
    uint32_t bits;
    memcpy(&bits, &value, sizeof bits);
    mix(bits);
}

static void test_float_basic(void) {
    for (uint8_t i = 0; i < 100; i++) {
        float a = (float)(int32_t)rng() / 65536.0f;
        float b = (float)(int16_t)rng() / 64.0f + 0.5f;
        mix_float(a);
        mix_float(a + b);
        mix_float(a - b);
        mix((uint32_t)(int32_t)a);
        mix((a < b) | (a == b) << 1 | (a >= b) << 2);
    }
}

static void test_float_mul_div(void) {
    for (uint8_t i = 0; i < 100; i++) {
        float a = (float)(int32_t)rng() / 65536.0f;
        float b = (float)(int16_t)rng() / 64.0f + 0.5f;
        mix_float(a * b);
        mix_float(a / b);
    }
}
#endif

int main(void) {
    hash = 2166136261u;
    test_int8();          finish_group();
    test_int16();         finish_group();
    test_int32();         finish_group();
    test_int64();         finish_group();
    test_crc();           finish_group();
    test_sort();          finish_group();
    test_memory();        finish_group();
    test_progmem();       finish_group();
    test_control_flow();  finish_group();
    test_bits();          finish_group();
#ifndef NO_FLOAT
    test_float_basic();   finish_group();
    test_float_mul_div(); finish_group();
#endif
#ifdef HOST
    fwrite(RESULTS, 1, GROUPS * 4, stdout);
#endif
    return 0;
}
