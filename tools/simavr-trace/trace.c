// Single-step firmware in simavr and write the CPU state after every
// instruction to stdout, for comparison against Microsim.
//
// Usage: simavr-trace <firmware.elf | flash.bin> [max-instructions]
//
// Output is a stream of binary records, little-endian:
//   0x01, pc (u16, word address), sp (u16), sreg (u8), cycle (u64), r0..r31
// followed by one final record:
//   0x02, RAM contents 0x0100..=0x08FF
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

int main(int argc, char **argv) {
    // The trace goes to the original stdout. Everything else written to
    // stdout from here on lands on stderr.
    FILE *trace = fdopen(dup(STDOUT_FILENO), "wb");
    if (!trace || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {
        perror("simavr-trace: stdout");
        return 1;
    }

    if (argc < 2) {
        fprintf(stderr, "usage: %s <firmware.elf | flash.bin> [max-instructions]\n", argv[0]);
        return 2;
    }
    const char *path = argv[1];
    uint64_t max_steps = argc > 2 ? strtoull(argv[2], NULL, 0) : UINT64_MAX;

    avr_t *avr = avr_make_mcu_by_name("atmega328p");
    if (!avr) {
        fprintf(stderr, "simavr has no atmega328p core\n");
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

        uint8_t record[46];
        uint8_t sreg;
        READ_SREG_INTO(avr, sreg);
        record[0] = 1;
        put16(record + 1, avr->pc >> 1);
        put16(record + 3, avr->data[R_SPL] | avr->data[R_SPH] << 8);
        record[5] = sreg;
        for (int i = 0; i < 8; i++) record[6 + i] = avr->cycle >> (8 * i);
        memcpy(record + 14, avr->data, 32);
        fwrite(record, 1, sizeof record, trace);

        if (avr->pc == before) break;
    }

    fputc(2, trace);
    fwrite(avr->data + 0x100, 1, 0x800, trace);
    return fflush(trace) == 0 ? 0 : 1;
}
