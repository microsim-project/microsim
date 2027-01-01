//! Tests of what a debugger has the core do, against the QingKeV2 Debug Manual
//! V1.0 ("DM") and the RISC-V External Debug Support Version 0.13.2 ("DS"),
//! which it follows. `riscv/src/qingke/debug_tests.rs` has those of the core.

use microsim_core::peripheral::Reset;
use microsim_core::sim::Time;

use super::swio::Bench;
use super::{DATA0, DATA1};
use crate::testing::*;

const DMCONTROL: u32 = 0x10;
const DMSTATUS: u32 = 0x11;
const ABSTRACTCS: u32 = 0x16;
const COMMAND: u32 = 0x17;
const ABSTRACTAUTO: u32 = 0x18;
const PROGBUF0: u32 = 0x20;
const HALTSUM0: u32 = 0x40;

const RAM: u32 = 0x2000_0000;
const RCC_RSTSCKR: u32 = 0x4002_1024;

const DCSR: u32 = 0x7B0;
const DPC: u32 = 0x7B1;
const X8: u32 = 0x1008;

/// How long the chip is in reset after NDMRESET, with some room: the
/// parameter tRSTTEMPO(other) is 300 us.
const RESET: Time = Time::from_us(320);

/// One whose core has halted, by DM table 3-15.
fn halted() -> Bench {
    let mut bench = Bench::active();
    bench.write(DMCONTROL, 0x8000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0382);
    bench.write(DMCONTROL, 0x0000_0001);
    bench
}

/// Run `command`, and return its CMDERR.
fn command(bench: &mut Bench, command: u32) -> u32 {
    bench.write(COMMAND, command);
    let abstractcs = bench.read(ABSTRACTCS);
    assert_eq!(abstractcs & !0x700, 0x0800_0002);
    abstractcs >> 8 & 7
}

/// DM table 3-20 and 3-22.
#[track_caller]
fn register(bench: &mut Bench, number: u32) -> u32 {
    assert_eq!(command(bench, 0x0022_0000 | number), 0);
    bench.read(0x04)
}

/// DM table 3-21 and 3-23.
#[track_caller]
fn register_set(bench: &mut Bench, number: u32, value: u32) {
    bench.write(0x04, value);
    assert_eq!(command(bench, 0x0023_0000 | number), 0);
}

/// DM tables 3-15 and 3-16, and 3-11.
#[test]
fn the_core_halts_and_resumes() {
    let mut bench = halted();
    assert_eq!(bench.read(HALTSUM0), 1);
    // dmcontrol shows neither request.
    assert_eq!(bench.read(DMCONTROL), 1);
    assert!(bench.mcu.cpu.halted());
    bench.write(DMCONTROL, 0x4000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0003_0C82);
    assert_eq!(bench.read(HALTSUM0), 0);
    assert!(!bench.mcu.cpu.halted());
    // The acknowledgement goes with the next request, which the core that runs
    // ignores: DS section 3.5.
    bench.write(DMCONTROL, 0x4000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0C82);
}

/// DM table 3-15 writes the request twice, the first to "make the debug module
/// work properly". DS section 3.12.2: only DMACTIVE can be written while it is
/// 0.
#[test]
fn the_write_that_sets_dmactive_requests_nothing() {
    let mut bench = Bench::active();
    bench.write(DMCONTROL, 0);
    bench.write(DMCONTROL, 0x8000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0C82);
    bench.write(DMCONTROL, 0x8000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0382);
}

/// DS section 3.12.2: "resumereq is ignored if haltreq is set."
#[test]
fn a_request_to_halt_goes_before_one_to_resume() {
    let mut bench = halted();
    bench.write(DMCONTROL, 0xC000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0382);
}

/// DM tables 3-20 to 3-23.
#[test]
fn a_command_reads_and_writes_registers() {
    let mut bench = halted();
    register_set(&mut bench, 0x1006, 0x1234_5678);
    register_set(&mut bench, 0x341, 0x0000_0100);
    assert_eq!(register(&mut bench, 0x1006), 0x1234_5678);
    assert_eq!(register(&mut bench, 0x341), 0x0000_0100);
}

/// DM tables 3-24 and 3-25, with the values that they write.
#[test]
fn a_program_reads_and_writes_memory() {
    let mut bench = halted();
    // sw x7,0(x5)
    bench.write(PROGBUF0, 0x0072_A023);
    bench.write(PROGBUF0 + 1, 0x0010_0073);
    bench.write(0x04, RAM);
    assert_eq!(command(&mut bench, 0x0023_1005), 0);
    bench.write(0x04, 0x89AB_CDEF);
    assert_eq!(command(&mut bench, 0x0027_1007), 0);
    assert_eq!(read(&mut bench.mcu, RAM), 0x89AB_CDEF);
    // lw x6,0(x5)
    bench.write(PROGBUF0, 0x0002_A303);
    assert_eq!([bench.read(PROGBUF0), bench.read(PROGBUF0 + 1)], [0x0002_A303, 0x0010_0073]);
    bench.write(0x04, RAM);
    assert_eq!(command(&mut bench, 0x0027_1005), 0);
    assert_eq!(command(&mut bench, 0x0022_1006), 0);
    assert_eq!(bench.read(0x04), 0x89AB_CDEF);
}

/// DM table 3-26, with the values that it writes.
#[test]
fn a_resumed_core_halts_again_after_a_single_step() {
    let mut bench = halted();
    register_set(&mut bench, DPC, 0);
    register_set(&mut bench, DCSR, 0x0000_8007);
    // The nop, and the jump back to it.
    for dpc in [4, 0] {
        bench.write(DMCONTROL, 0x4000_0001);
        assert_eq!(bench.read(DMSTATUS), 0x0003_0382);
        assert_eq!(register(&mut bench, DPC), dpc);
    }
    register_set(&mut bench, DCSR, 0x0000_0003);
    bench.write(DMCONTROL, 0x4000_0001);
    assert_eq!(bench.read(DMSTATUS), 0x0003_0C82);
}

/// DM table 3-7. DS section 3.12.6: "If cmderr is non-zero, writes to this
/// register are ignored."
#[test]
fn an_error_stays_until_it_is_cleared() {
    let mut bench = Bench::active();
    assert_eq!(command(&mut bench, 0x0022_1008), 4);
    let mut bench = halted();
    // Quick access, access to memory, and 64 and 128 bits.
    for unsupported in [0x0100_0000, 0x0200_0000, 0x0032_1008, 0x0042_1008] {
        assert_eq!(command(&mut bench, unsupported), 2);
        bench.write(ABSTRACTCS, 0x700);
    }
    // A write to marchid, which is an exception.
    assert_eq!(command(&mut bench, 0x0023_0F12), 3);
    bench.write(0x04, 7);
    assert_eq!(command(&mut bench, 0x0022_1008), 3);
    assert_eq!(bench.read(0x04), 7);
    // Each bit is cleared with a 1. minichlink writes PROGBUFSIZE too.
    bench.write(ABSTRACTCS, 0x100);
    assert_eq!(bench.read(ABSTRACTCS), 0x0800_0202);
    bench.write(ABSTRACTCS, 0x0800_0700);
    assert_eq!(command(&mut bench, 0x0022_1008), 0);
}

/// DM table 3-8 has AARSIZE and REGNO for a transfer. ch32fun's minichlink
/// writes some without one.
#[test]
fn a_command_without_a_transfer_ignores_its_register() {
    let mut bench = halted();
    register_set(&mut bench, X8, 1);
    // c.addi x8, 1 and c.ebreak.
    bench.write(PROGBUF0, 0x9002_0405);
    for run in [0x0024_0000, 0x0024_1000, 0x0004_0000] {
        assert_eq!(command(&mut bench, run), 0);
    }
    assert_eq!(register(&mut bench, X8), 4);
}

/// DM table 3-8: "Automatically increase the value of regno after accessing the
/// register".
#[test]
fn aarpostincrement_goes_to_the_next_register() {
    let mut bench = halted();
    for (number, value) in [(0x1008, 8), (0x1009, 9), (0x100A, 10)] {
        register_set(&mut bench, number, value);
    }
    bench.write(COMMAND, 0x002A_1008);
    bench.write(ABSTRACTAUTO, 1);
    assert_eq!([8, 9, 10].map(|_| bench.read(0x04)), [8, 9, 10]);
}

/// DM table 3-9: "the corresponding read or write" executes the command again.
/// A read has the value from before that.
#[test]
fn abstractauto_repeats_the_command_with_an_access() {
    let mut bench = halted();
    // lw x8, 0(x9), which goes on from word to word, as sw x8, 0(x9) does.
    register_set(&mut bench, 0x1009, RAM);
    // c.sw x8, 0(x9), c.addi x9, 4 and c.ebreak.
    bench.write(PROGBUF0, 0x0491_C080);
    bench.write(PROGBUF0 + 1, 0x9002_9002);
    bench.write(0x04, 1);
    assert_eq!(command(&mut bench, 0x0027_1008), 0);
    bench.write(ABSTRACTAUTO, 0xFFFF_FFFF);
    assert_eq!(bench.read(ABSTRACTAUTO), 0x00FF_0003);
    bench.write(ABSTRACTAUTO, 1);
    for value in [2, 3] {
        bench.write(0x04, value);
    }
    assert_eq!([0, 4, 8].map(|n| read(&mut bench.mcu, RAM + n)), [1, 2, 3]);
    // data1 and the program buffer do not repeat it, until their bits are set.
    bench.write(0x05, 9);
    assert_eq!(read(&mut bench.mcu, RAM + 12), 0);
    bench.write(ABSTRACTAUTO, 1 << 17 | 1 << 1);
    bench.write(0x05, 9);
    assert_eq!(bench.read(PROGBUF0 + 1), 0x9002_9002);
    assert_eq!([12, 16, 20].map(|n| read(&mut bench.mcu, RAM + n)), [3, 3, 0]);
}

/// DM table 3-7: error 1 is for writes to command, abstractcs and abstractauto
/// and for reads and writes of the data and program buffer registers.
#[test]
fn what_needs_the_module_while_a_command_runs_is_error_1() {
    let busy = || {
        let mut bench = halted();
        // c.j 0
        bench.write(PROGBUF0, 0x0001_A001);
        bench.write(COMMAND, 0x0024_0000);
        assert_eq!(bench.read(ABSTRACTCS), 0x0800_1002);
        bench
    };
    let writes = [COMMAND, ABSTRACTCS, ABSTRACTAUTO, 0x04, 0x05, PROGBUF0, PROGBUF0 + 7];
    for register in writes {
        let mut bench = busy();
        bench.write(register, 0);
        assert_eq!(bench.read(ABSTRACTCS), 0x0800_1102, "{register:#x}");
    }
    for register in [0x04, PROGBUF0] {
        let mut bench = busy();
        bench.read(register);
        assert_eq!(bench.read(ABSTRACTCS), 0x0800_1102, "{register:#x}");
    }
    // These go on.
    let mut bench = busy();
    assert_eq!(bench.read(DMSTATUS), 0x0000_0382);
    assert_eq!(bench.read(ABSTRACTAUTO), 0);
    assert_eq!(bench.read(ABSTRACTCS), 0x0800_1002);
    // DS section 3.6: the debugger "must not write 1 to haltreq, resumereq,
    // ackhavereset", and ends a command that hangs with ndmreset.
    for request in [0x8000_0001, 0x4000_0001, 0x1000_0001] {
        let fault = busy().write_try(DMCONTROL, request).unwrap_err();
        assert!(fault.contains("while an abstract command runs"), "{fault}");
    }
    bench.write(DMCONTROL, 3);
    assert_eq!(bench.read(ABSTRACTCS), 0x0800_0402);
}

/// DM table 3-17. The flag is a software reset's, which no document says.
#[test]
fn ndmreset_resets_the_chip_while_it_is_set() {
    let mut bench = Bench::active();
    set(&mut bench.mcu, RCC_RSTSCKR, 1 << 24);
    bench.write(0x04, 5);
    bench.write(DMCONTROL, 0x0000_0003);
    assert_eq!(bench.read(DMCONTROL), 3);
    assert_eq!(bench.read(DMSTATUS), 0x000C_3082);
    // It lasts longer than the chip's own reset would.
    wait(&mut bench.mcu, Time::from_ms(2));
    assert_eq!(bench.read(DMSTATUS), 0x000C_3082);
    assert_eq!(bench.mcu.cpu.pc, 0);
    bench.write(DMCONTROL, 0x0000_0001);
    bench.write(DMCONTROL, 0x1000_0001);
    assert_eq!(bench.read(DMSTATUS) & 0x000C_0000, 0);
    wait(&mut bench.mcu, RESET);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0C82);
    assert_eq!(bench.read(0x04), 5);
    assert_eq!(read(&mut bench.mcu, RCC_RSTSCKR) >> 24, 0x10);
}

/// DM table 3-18, and 3-12: a cause of 5 is "Entering debug mode directly after
/// microprocessor reset".
#[test]
fn a_halt_request_through_a_reset_halts_before_the_first_instruction() {
    let mut bench = halted();
    bench.write(PROGBUF0, 0x9002_0405);
    register_set(&mut bench, DPC, 4);
    bench.write(DMCONTROL, 0x8000_0001);
    bench.write(DMCONTROL, 0x8000_0003);
    assert_eq!(bench.read(DMSTATUS), 0x000C_3082);
    bench.write(DMCONTROL, 0x8000_0001);
    bench.write(DMCONTROL, 0x9000_0001);
    wait(&mut bench.mcu, RESET);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0382);
    bench.write(DMCONTROL, 0x0000_0001);
    assert_eq!(register(&mut bench, DPC), 0);
    assert_eq!(register(&mut bench, DCSR), 0x4000_0143);
    // The program buffer is the module's, which the reset leaves alone.
    register_set(&mut bench, X8, 1);
    assert_eq!(command(&mut bench, 0x0024_0000), 0);
    assert_eq!(register(&mut bench, X8), 2);
}

/// As the IWDG's would be.
#[test]
fn a_reset_ends_the_debug_mode() {
    let mut bench = halted();
    bench.mcu.reset(Reset::Software).unwrap();
    assert_eq!(bench.read(DMSTATUS), 0x000C_3082);
    wait(&mut bench.mcu, RESET);
    assert_eq!(bench.read(DMSTATUS), 0x000C_0C82);
}

/// DM table 3-19: DMACTIVE at 0 resets the module, NDMRESET with it.
#[test]
fn turning_the_module_off_ends_its_reset() {
    let mut bench = halted();
    bench.write(PROGBUF0, 1);
    bench.write(ABSTRACTAUTO, 2);
    bench.write(DMCONTROL, 0x0000_0003);
    assert_eq!(bench.read(DMCONTROL), 3);
    bench.write(DMCONTROL, 0x0000_0002);
    assert_eq!(bench.read(DMCONTROL), 0);
    wait(&mut bench.mcu, RESET);
    bench.write(DMCONTROL, 1);
    assert_eq!(bench.read(DMSTATUS), 0x0000_0C82);
    assert_eq!([PROGBUF0, ABSTRACTAUTO].map(|register| bench.read(register)), [0, 0]);
}

/// No document says what the core does then.
#[test]
fn turning_the_module_off_while_the_core_is_halted_is_refused() {
    let fault = halted().write_try(DMCONTROL, 0).unwrap_err();
    assert!(fault.contains("while the core is halted"), "{fault}");
}

/// DM table 3-6 has the data registers in memory, where a program reaches them
/// too. ch32fun's minichlink has it fetch and store through them.
#[test]
fn a_program_reaches_the_data_registers() {
    let mut bench = halted();
    register_set(&mut bench, 0x100A, DATA0);
    // c.lw x8, 0(x10), c.sw x8, 4(x10) and c.ebreak.
    bench.write(PROGBUF0, 0xC140_4100);
    bench.write(PROGBUF0 + 1, 0x9002);
    bench.write(0x04, 0x0BAD_CAFE);
    assert_eq!(command(&mut bench, 0x0024_0000), 0);
    assert_eq!(bench.read(0x05), 0x0BAD_CAFE);
    assert_eq!(read(&mut bench.mcu, DATA1), 0x0BAD_CAFE);
}
