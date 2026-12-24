// Single-step a flash image on Unicorn's Cortex-M0, its Cortex-M4 or its
// Cortex-M33, and write the CPU state after every instruction to stdout, for
// comparison against Microsim.
//
// Usage: unicorn-trace [--cortex-m4 | --cortex-m33] <flash.bin> [max-instructions]
//
// The image is placed at 0x08000000 and also seen at address 0, like flash
// on an STM32C031; 12 KiB of RAM sit at 0x20000000. The stack pointer and
// the entry point come from the vector table.
//
// Output is a stream of binary records, little-endian:
//   0x01, r0..r15, xPSR, MSP, PSP, PRIMASK, CONTROL (all u32)
// after each instruction, and at the end one of:
//   0x02, RAM contents (12 KiB)                when the program halts
//   0x03, Unicorn error (u32), PC (u32)        when Unicorn stops it
//
// The run halts at an instruction that branches to itself, or after
// max-instructions.
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <unicorn/unicorn.h>

#define FLASH_BASE 0x08000000u
#define FLASH_SIZE (32u * 1024)
#define RAM_BASE 0x20000000u
#define RAM_SIZE (12u * 1024)

static void put32(uint32_t v) {
    uint8_t b[4] = {v, v >> 8, v >> 16, v >> 24};
    fwrite(b, 1, 4, stdout);
}

static uint32_t reg(uc_engine *uc, int id) {
    uint32_t v = 0;
    uc_reg_read(uc, id, &v);
    return v;
}

static void check(uc_err err, const char *what) {
    if (err != UC_ERR_OK) {
        fprintf(stderr, "%s: %s\n", what, uc_strerror(err));
        exit(1);
    }
}

int main(int argc, char **argv) {
    const char *program = argv[0];
    int m4 = argc > 1 && strcmp(argv[1], "--cortex-m4") == 0;
    int m33 = argc > 1 && strcmp(argv[1], "--cortex-m33") == 0;
    if (m4 || m33) {
        argc--;
        argv++;
    }
    if (argc < 2) {
        fprintf(stderr, "usage: %s [--cortex-m4 | --cortex-m33] <flash.bin> [max-instructions]\n", program);
        return 2;
    }
    uint64_t max_steps = argc > 2 ? strtoull(argv[2], NULL, 0) : UINT64_MAX;

    static uint8_t flash[FLASH_SIZE];
    memset(flash, 0xff, sizeof flash);
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }
    size_t len = fread(flash, 1, sizeof flash, f);
    fclose(f);
    if (len < 8) {
        fprintf(stderr, "%s: too short for a vector table\n", argv[1]);
        return 1;
    }

    uc_engine *uc;
    check(uc_open(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS, &uc), "uc_open");
    int model = m33 ? UC_CPU_ARM_CORTEX_M33 : m4 ? UC_CPU_ARM_CORTEX_M4 : UC_CPU_ARM_CORTEX_M0;
    check(uc_ctl_set_cpu_model(uc, model), "set CPU model");
    check(uc_mem_map(uc, 0, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC), "map flash alias");
    check(uc_mem_map(uc, FLASH_BASE, FLASH_SIZE, UC_PROT_READ | UC_PROT_EXEC), "map flash");
    check(uc_mem_map(uc, RAM_BASE, RAM_SIZE, UC_PROT_READ | UC_PROT_WRITE), "map RAM");
    check(uc_mem_write(uc, 0, flash, FLASH_SIZE), "write flash alias");
    check(uc_mem_write(uc, FLASH_BASE, flash, FLASH_SIZE), "write flash");

    uint32_t sp = (flash[0] | flash[1] << 8 | flash[2] << 16 | (uint32_t)flash[3] << 24) & ~3u;
    uint32_t pc = flash[4] | flash[5] << 8 | flash[6] << 16 | (uint32_t)flash[7] << 24;
    uc_reg_write(uc, UC_ARM_REG_MSP, &sp);
    uc_reg_write(uc, UC_ARM_REG_SP, &sp);
    // The flags are UNKNOWN at reset; Microsim clears them, and Unicorn
    // would start with Z set.
    uint32_t xpsr = 1u << 24;
    uc_reg_write(uc, UC_ARM_REG_XPSR, &xpsr);

    for (uint64_t step = 0; step < max_steps; step++) {
        uint16_t op = 0;
        uc_mem_read(uc, pc & ~1u, &op, 2);
        int halts = op == 0xe7fe; // b .

        uc_err err = uc_emu_start(uc, pc | 1, 0xffffffff, 0, 1);
        pc = reg(uc, UC_ARM_REG_PC);
        // Unicorn ends a YIELD with this error, after executing it.
        if (err == UC_ERR_INSN_INVALID && op == 0xbf10) err = UC_ERR_OK;
        if (err != UC_ERR_OK) {
            putchar(0x03);
            put32(err);
            put32(pc);
            return 0;
        }

        // ARMv6-M has no Q flag, but Unicorn's Cortex-M0 lets MSR set it.
        uint32_t psr = reg(uc, UC_ARM_REG_XPSR);
        if (!m4 && !m33 && psr & (1u << 27)) {
            psr &= ~(1u << 27);
            uc_reg_write(uc, UC_ARM_REG_XPSR, &psr);
        }

        // Unicorn sets CONTROL bit 3, ARMv8-M's SFPA, along with FPCA.
        // ARMv7-M's CONTROL has no bit 3, and nor has ARMv8-M's without the
        // Security Extension, which Unicorn's Cortex-M33 has and Microsim's
        // has not.
        uint32_t control = reg(uc, UC_ARM_REG_CONTROL);
        if ((m4 || m33) && control & (1u << 3)) {
            control &= ~(1u << 3);
            uc_reg_write(uc, UC_ARM_REG_CONTROL, &control);
        }

        putchar(0x01);
        static const int regs[] = {
            UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,  UC_ARM_REG_R3,  UC_ARM_REG_R4,  UC_ARM_REG_R5,
            UC_ARM_REG_R6, UC_ARM_REG_R7, UC_ARM_REG_R8,  UC_ARM_REG_R9,  UC_ARM_REG_R10, UC_ARM_REG_R11,
            UC_ARM_REG_R12, UC_ARM_REG_SP, UC_ARM_REG_LR, UC_ARM_REG_PC,  UC_ARM_REG_XPSR, UC_ARM_REG_MSP,
            UC_ARM_REG_PSP, UC_ARM_REG_PRIMASK, UC_ARM_REG_CONTROL,
        };
        for (size_t i = 0; i < sizeof regs / sizeof regs[0]; i++) put32(reg(uc, regs[i]));

        if (halts) break;
    }

    static uint8_t ram[RAM_SIZE];
    uc_mem_read(uc, RAM_BASE, ram, RAM_SIZE);
    putchar(0x02);
    fwrite(ram, 1, RAM_SIZE, stdout);
    uc_close(uc);
    return 0;
}
