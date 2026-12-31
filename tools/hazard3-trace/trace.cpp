// Run a flash image on Hazard3's RTL, configured as on the RP2350, and write
// the core's state after every instruction to stdout, for comparison against
// Microsim.
//
// Usage: hazard3-trace <flash.bin> [max-instructions]
//
// The memory is that of Microsim's bare RISC-V machine: 64 KiB of flash at
// 0, where the core starts, and 64 KiB of RAM at 0x20000000. Both answer
// without wait states. Exclusive accesses succeed in RAM only, with a
// reservation granule of 16 bytes that only exclusive writes end. An access
// outside memory gets AHB's error response, which takes two cycles.
//
// Output is a stream of binary records, little-endian:
//   0x01, PC (u32), x1..x31 (u32), cycles (u32)
// for each instruction that retires or raises an exception, and at the end
// one of:
//   0x02, RAM contents (64 KiB)                when the program halts
//   0x03, address (u32)                        on a write to flash
//   0x04, PC (u32)                             when no instruction finishes
//                                              for 100000 cycles, as when
//                                              the core sleeps for good: PC
//                                              is the last that finished
//
// The registers are those after the instruction has written its result.
// Its cycles run from the first in which it is in stage 2, X, to the first
// in which the next one is. A stall in X counts for the instruction that
// stalls, and a bubble after a jump for the jump.
//
// The run halts when an instruction finishes twice in a row at the same PC,
// as one that jumps to itself does, or after max-instructions.
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "Vtop.h"
#include "verilated.h"

static const uint32_t FLASH_BASE = 0x00000000;
static const uint32_t FLASH_SIZE = 64 * 1024;
static const uint32_t RAM_BASE = 0x20000000;
static const uint32_t RAM_SIZE = 64 * 1024;
static const uint32_t GRANULE = 16;
static const uint64_t STUCK = 100000;

static uint8_t flash[FLASH_SIZE];
static uint8_t ram[RAM_SIZE];

static void put32(uint32_t v) {
    uint8_t b[4] = {uint8_t(v), uint8_t(v >> 8), uint8_t(v >> 16), uint8_t(v >> 24)};
    fwrite(b, 1, 4, stdout);
}

// The byte of memory at addr, or null outside memory.
static uint8_t *locate(uint32_t addr, bool *in_flash) {
    if (addr - FLASH_BASE < FLASH_SIZE) {
        *in_flash = true;
        return &flash[addr - FLASH_BASE];
    }
    if (addr - RAM_BASE < RAM_SIZE) {
        *in_flash = false;
        return &ram[addr - RAM_BASE];
    }
    return nullptr;
}

// The aligned word that contains addr, or null outside memory.
static uint8_t *word(uint32_t addr, bool *in_flash) {
    return locate(addr & ~3u, in_flash);
}

static uint32_t load32(const uint8_t *p) {
    return p[0] | p[1] << 8 | p[2] << 16 | uint32_t(p[3]) << 24;
}

[[noreturn]] static void flash_write(uint32_t addr) {
    fputc(0x03, stdout);
    put32(addr);
    fflush(stdout);
    exit(0);
}

// An AHB transfer in its data phase.
struct Transfer {
    bool active;
    uint32_t addr;
    uint32_t size;
    bool write;
    bool excl;
    // It is in the second cycle of an error response.
    bool failing;
};

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s <flash.bin> [max-instructions]\n", argv[0]);
        return 2;
    }
    uint64_t max_steps = argc > 2 ? strtoull(argv[2], nullptr, 0) : UINT64_MAX;

    memset(flash, 0xff, sizeof flash);
    FILE *f = fopen(argv[1], "rb");
    if (!f) {
        perror(argv[1]);
        return 1;
    }
    fread(flash, 1, sizeof flash, f);
    fclose(f);

    Verilated::commandArgs(argc, argv);
    Vtop top;
    top.i_hready = 1;
    top.i_hresp = 0;
    top.d_hready = 1;
    top.d_hresp = 0;
    top.irq = 0;
    top.soft_irq = 0;
    top.timer_irq = 0;

    top.rst_n = 0;
    top.clk = 0;
    top.eval();
    for (int i = 0; i < 4; i++) {
        top.clk = 1;
        top.eval();
        top.clk = 0;
        top.eval();
    }
    top.rst_n = 1;
    top.eval();

    Transfer i_dph = {}, d_dph = {};
    // The granule an exclusive read reserved, if any.
    bool reserved = false;
    uint32_t reservation = 0;

    // The instruction that finished last: its PC, the cycle it entered X,
    // and the registers once it has written its result.
    bool have_prev = false;
    uint32_t prev_pc = 0;
    uint64_t prev_start = 0;
    uint64_t prev_finished = 0;
    bool prev_written = false;
    uint32_t prev_regs[32] = {};
    // The cycle the instruction now in X entered it, if one is, and its PC.
    bool started = false;
    uint64_t start = 0;
    uint32_t start_pc = 0;
    uint64_t steps = 0;

    for (uint64_t cycle = 0;; cycle++) {
        if (cycle - prev_finished > STUCK) {
            fputc(0x04, stdout);
            put32(prev_pc);
            fflush(stdout);
            return 0;
        }
        // Data phases: answer reads, and decide exclusive writes.
        bool in_flash;
        // The first cycle of an error response has HREADY low, and the second
        // has it high.
        bool i_fails = i_dph.active && !word(i_dph.addr, &in_flash);
        top.i_hresp = i_fails;
        top.i_hready = !i_fails || i_dph.failing;
        if (i_dph.active) {
            uint8_t *p = word(i_dph.addr, &in_flash);
            top.i_hrdata = p ? load32(p) : 0;
        }
        bool d_fails = d_dph.active && !word(d_dph.addr, &in_flash);
        top.d_hresp = d_fails;
        top.d_hready = !d_fails || d_dph.failing;
        bool exokay = false;
        if (d_dph.active && !d_fails) {
            uint8_t *p = word(d_dph.addr, &in_flash);
            if (d_dph.write && in_flash)
                flash_write(d_dph.addr);
            if (d_dph.excl && !in_flash) {
                uint32_t granule = d_dph.addr & ~(GRANULE - 1);
                if (d_dph.write) {
                    exokay = reserved && reservation == granule;
                    reserved = false;
                } else {
                    exokay = true;
                    reserved = true;
                    reservation = granule;
                }
            } else if (d_dph.excl && !d_dph.write) {
                reserved = false;
            }
            if (!d_dph.write)
                top.d_hrdata = load32(p);
        }
        top.d_hexokay = exokay;
        top.eval();

        // Address phases.
        Transfer i_aph = {bool(top.i_htrans & 2), top.i_haddr, top.i_hsize, false, false, false};
        Transfer d_aph = {bool(top.d_htrans & 2), top.d_haddr, top.d_hsize, bool(top.d_hwrite),
                          bool(top.d_hexcl), false};

        // Write data arrives in the data phase. A failed exclusive write
        // leaves memory alone.
        if (d_dph.active && !d_fails && d_dph.write && (!d_dph.excl || exokay)) {
            uint8_t *p = locate(d_dph.addr, &in_flash);
            uint32_t data = top.d_hwdata >> 8 * (d_dph.addr & 3);
            for (uint32_t i = 0; i < 1u << d_dph.size; i++)
                p[i] = uint8_t(data >> 8 * i);
        }

        if (!started && top.in_x) {
            started = true;
            start = cycle;
            start_pc = top.pc;
        }
        bool finish = top.finish || top.uop_failed;
        bool m_stall = top.m_stall;
        if (top.excepting)
            started = false;

        top.clk = 1;
        top.eval();
        top.clk = 0;
        top.eval();
        // The bus takes an address phase once the data phase before it is over.
        if (top.i_hready)
            i_dph = i_aph;
        else
            i_dph.failing = true;
        if (top.d_hready)
            d_dph = d_aph;
        else
            d_dph.failing = true;

        // An instruction writes its result in stage 3, M, in the first cycle
        // after it leaves X in which M does not stall. The next instruction
        // writes nothing before then, not even a micro-op of Zcmp.
        if (have_prev && !prev_written && cycle > prev_finished && !m_stall) {
            for (int r = 1; r < 32; r++)
                prev_regs[r] = top.regs[r];
            prev_written = true;
        }
        if (!finish)
            continue;
        started = false;
        if (have_prev) {
            if (!prev_written) {
                fprintf(stderr, "hazard3-trace: %08x finished before %08x wrote its result\n",
                        start_pc, prev_pc);
                return 1;
            }
            fputc(0x01, stdout);
            put32(prev_pc);
            for (int r = 1; r < 32; r++)
                put32(prev_regs[r]);
            put32(uint32_t(start - prev_start));
            steps++;
            if (start_pc == prev_pc || steps >= max_steps)
                break;
        }
        have_prev = true;
        prev_pc = start_pc;
        prev_start = start;
        prev_finished = cycle;
        prev_written = false;
    }

    fputc(0x02, stdout);
    fwrite(ram, 1, sizeof ram, stdout);
    fflush(stdout);
    return 0;
}
