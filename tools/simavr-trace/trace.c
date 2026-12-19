// Single-step firmware in simavr and write the CPU state after every
// instruction to stdout, for comparison against Microsim.
//
// Usage: simavr-trace [--mcu name] <firmware.elf | flash.bin> [max-instructions]
//
// The MCU is an ATmega328P unless --mcu names another of simavr's, such as
// atmega2560.
//
// Output is a stream of binary records, little-endian:
//   0x01, pc (u32, word address), sp (u16), sreg (u8), cycle (u64), r0..r31
// followed by one final record:
//   0x02, start (u16), length (u16), the contents of SRAM: from the end of
//   the I/O registers to the end of SRAM
//
// The run ends at an instruction that jumps to itself, or after
// max-instructions.
//
// Anything simavr itself prints goes to stderr. Release 1.7 prints what it
// loads on stdout, which would corrupt the trace.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "sim_avr.h"
#include "sim_core.h"
#include "sim_elf.h"

static void put16(uint8_t *p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static void put32(uint8_t *p, uint32_t v) { put16(p, v); put16(p + 2, v >> 16); }

int main(int argc, char **argv) {
    // The trace goes to the original stdout. Everything else written to
    // stdout from here on lands on stderr.
    FILE *trace = fdopen(dup(STDOUT_FILENO), "wb");
    if (!trace || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        perror("simavr-trace: stdout");
        return 1;
    }

    const char *mcu = "atmega328p";
    if (argc > 2 && strcmp(argv[1], "--mcu") == 0) {
        mcu = argv[2];
        argc -= 2;
        argv += 2;
    }
    if (argc < 2) {
        fprintf(stderr, "usage: simavr-trace [--mcu name] <firmware.elf | flash.bin> [max-instructions]\n");
        return 2;
    }
    const char *path = argv[1];
    uint64_t max_steps = argc > 2 ? strtoull(argv[2], NULL, 0) : UINT64_MAX;

    avr_t *avr = avr_make_mcu_by_name(mcu);
    if (!avr) {
        fprintf(stderr, "simavr has no %s core\n", mcu);
        return 1;
    }
    avr_init(avr);

    size_t len = strlen(path);
    if (len > 4 && strcmp(path + len - 4, ".elf") == 0) {
        elf_firmware_t firmware = {0};
        if (elf_read_firmware(path, &firmware) != 0) {
            fprintf(stderr, "cannot read %s\n", path);
            return 1;
        }
        avr_load_firmware(avr, &firmware);
    } else {
        FILE *f = fopen(path, "rb");
        if (!f) {
            perror(path);
            return 1;
        }
        size_t n = fread(avr->flash, 1, avr->flashend + 1, f);
        fclose(f);
        if (n == 0) {
            fprintf(stderr, "%s is empty\n", path);
            return 1;
        }
    }
    avr->pc = 0;

    static char buffer[1 << 20];
    setvbuf(trace, buffer, _IOFBF, sizeof buffer);

    for (uint64_t step = 0; step < max_steps; step++) {
        avr_flashaddr_t before = avr->pc;
        avr->pc = avr_run_one(avr);

        uint8_t record[48];
        uint8_t sreg;
        READ_SREG_INTO(avr, sreg);
        record[0] = 1;
        put32(record + 1, avr->pc >> 1);
        put16(record + 5, avr->data[R_SPL] | avr->data[R_SPH] << 8);
        record[7] = sreg;
        for (int i = 0; i < 8; i++) record[8 + i] = avr->cycle >> (8 * i);
        memcpy(record + 16, avr->data, 32);
        fwrite(record, 1, sizeof record, trace);

        if (avr->pc == before) break;
    }

    uint16_t start = avr->ioend + 1;
    uint16_t length = avr->ramend + 1 - start;
    uint8_t header[5] = {2};
    put16(header + 1, start);
    put16(header + 3, length);
    fwrite(header, 1, sizeof header, trace);
    fwrite(avr->data + start, 1, length, trace);
    return fflush(trace) == 0 ? 0 : 1;
}
