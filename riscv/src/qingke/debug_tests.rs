//! The debug mode on a generic chip, whose debug module passes on what the test
//! tells the core and notes what the core says.
//!
//! "DM" is the QingKeV2 Debug Manual V1.0, and "DS" RISC-V External Debug
//! Support Version 0.13.2, which it follows. The clock runs at 1 MHz, so a
//! cycle is a microsecond.

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeripheralId, Reset, Signal};
use microsim_core::sim::{Sim, Time};
use microsim_core::{ComponentFault, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};

use super::debug::{from_core, to_core};
use super::{Builder, Config, Mcu, Standalone};
use crate::Size;

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
/// The registers of the debug module: a signal of its number with the last
/// word written to [`SECOND`].
const TELL: u32 = 0x4000_0000;
const SECOND: u32 = 0x4000_0100;
/// A register whose accesses take 25 cycles to answer, with 7 for a read.
const SLOW: u32 = 0x4000_0104;

const A0: usize = 10;
const A1: usize = 11;
const S0: usize = 8;

const DCSR: u32 = 0x7B0;
const DPC: u32 = 0x7B1;
const MEPC: u32 = 0x341;
const MCAUSE: u32 = 0x342;
/// The registers x8 and x10 in a command.
const X8: u32 = 0x1008;
const X10: u32 = 0x100A;

/// The bits of a command that reads and writes a register, and that runs the
/// program buffer. DM table 3-8.
const READ: u32 = 0x0022_0000;
const WRITE: u32 = 0x0023_0000;
const RUN: u32 = 0x0004_0000;

const EBREAK: u32 = 0x0010_0073;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32ec_zicsr_zifencei", $text)
    };
}

/// What the stand-in for a debug module has.
#[derive(Clone, Default)]
struct Module {
    second: u32,
    heard: Vec<(u32, u32)>,
}

impl MemoryMapped for Module {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        Ok(0)
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr {
            SECOND => self.second = value,
            SLOW => cx.defer()?,
            _ => {
                let number = (addr - TELL) / 4;
                cx.core_signal(0, Signal { number, data: [value, self.second] });
            }
        }
        Ok(())
    }
}

impl Registers for Module {
    /// Keeps what it heard.
    fn reset(&mut self, _: &Module, _: Reset, _: &mut BusCx) {}

    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.heard.push((signal.number, signal.data[0]));
        Ok(())
    }
}

async fn answer_slowly(cx: Cx<Module>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(25).await;
        cx.answer(access, Ok(7));
    }
}

/// Something that always has work to do, so that the chip never halts for good.
async fn tick(cx: Cx<Module>) {
    loop {
        cx.clocks(1_000).await;
    }
}

struct Bench {
    mcu: Standalone,
    module: PeripheralId,
}

impl Bench {
    fn new(elf: &[u8]) -> Bench {
        // The stand-in does nothing about deep sleep.
        let config = Config { reset_vector: 0, vectors: 39, deep_sleep: true };
        let mut builder = Builder::new("TEST", config, 1_000_000);
        builder
            .memory("flash", FLASH, 0x1000, false, 0xFF)
            .alias(0, "flash")
            .memory("ram", RAM, 0x1000, true, 0);
        let module = Async::new(Module::default(), answer_slowly);
        let module = builder.peripheral("DM", TELL, TELL + 0x1FF, module);
        builder.unmapped("TICK", Async::new(Module::default(), tick));
        builder.hears_core(module);
        let mut sim = Sim::new();
        let rails = sim.rails_add("VCC", "GND");
        let id = Mcu::builder("U1", builder).rails(rails).build(&mut sim).unwrap();
        let mut mcu = Standalone { sim, id, rails };
        mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
        Bench { mcu, module }
    }

    /// One whose core has been halted after `cycles`.
    fn halted(elf: &[u8], cycles: u64) -> Bench {
        let mut bench = Bench::new(elf);
        bench.run(cycles).unwrap();
        bench.halt();
        bench
    }

    /// Halt the core.
    #[track_caller]
    fn halt(&mut self) {
        self.tell(to_core::HALT, 1, 0);
        self.run(20).unwrap();
        self.tell(to_core::HALT, 0, 0);
        assert!(self.mcu.cpu.halted());
        assert_eq!(self.heard(), [(from_core::HALTED, 0)]);
    }

    /// Let `cycles` pass. The error is the fault's text.
    fn run(&mut self, cycles: u64) -> Result<(), String> {
        let until = self.mcu.now() + Time::from_us(cycles);
        self.mcu.advance_to(until).map(drop).map_err(|fault| fault.to_string())
    }

    fn tell(&mut self, number: u32, first: u32, second: u32) {
        self.mcu.write(SECOND, Size::Word, second).unwrap();
        self.mcu.write(TELL + 4 * number, Size::Word, first).unwrap();
    }

    /// What the debug module has heard since this was last asked.
    fn heard(&mut self) -> Vec<(u32, u32)> {
        let module = self.mcu.chip.io.peripherals.typed_mut::<Async<Module>>(self.module);
        std::mem::take(&mut module.registers_mut().heard)
    }

    /// Run a command. Returns what it read, if it did, and its error.
    fn command_try(&mut self, command: u32, data: u32) -> Result<(Option<u32>, u32), String> {
        self.heard();
        self.tell(to_core::COMMAND, command, data);
        self.run(200)?;
        Ok(match self.heard()[..] {
            [(from_core::READ, value), (from_core::DONE, error)] => (Some(value), error),
            [(from_core::DONE, error)] => (None, error),
            ref heard => panic!("{heard:?}"),
        })
    }

    #[track_caller]
    fn read(&mut self, register: u32) -> u32 {
        let (value, error) = self.command_try(READ | register, 0).unwrap();
        assert_eq!(error, 0);
        value.expect("a read reads")
    }

    #[track_caller]
    fn write(&mut self, register: u32, value: u32) {
        assert_eq!(self.command_try(WRITE | register, value), Ok((None, 0)));
    }

    /// Put `words` into the program buffer.
    fn program(&mut self, words: &[u32]) {
        for (number, &word) in (0..).zip(words) {
            self.tell(to_core::PROGRAM, number, word);
        }
    }

    /// Resume, and run for `cycles`.
    fn resume(&mut self, cycles: u64) {
        self.tell(to_core::RESUME, 0, 0);
        self.run(cycles).unwrap();
    }
}

/// Counts in a0.
const COUNT: fn() -> &'static [u8] = || {
    asm!(
        "
        1: addi a0, a0, 1
        j 1b
        "
    )
};

/// DM tables 3-15 and 3-16. dpc is the "address of the next instruction to be
/// executed when entering Debug", and the cause is 3.
#[test]
fn a_halted_core_does_nothing_until_it_resumes() {
    let mut bench = Bench::new(COUNT());
    bench.run(30).unwrap();
    bench.tell(to_core::HALT, 1, 0);
    bench.run(3).unwrap();
    assert_eq!(bench.heard(), [(from_core::HALTED, 0)]);
    let count = bench.mcu.cpu.x(A0);
    assert!(count >= 10);
    bench.run(100).unwrap();
    assert_eq!(bench.mcu.cpu.x(A0), count);
    assert_eq!(bench.read(DCSR), 0x4000_00C3);
    assert!([0, 2].contains(&bench.read(DPC)));
    bench.tell(to_core::HALT, 0, 0);
    bench.resume(30);
    assert_eq!(bench.heard(), [(from_core::RESUMED, 0)]);
    assert!(bench.mcu.cpu.x(A0) >= count + 8);
    assert!(!bench.mcu.cpu.halted());
}

/// DS section 3.5: "Resume requests are ignored by running harts."
#[test]
fn a_running_core_ignores_a_request_to_resume() {
    let mut bench = Bench::new(COUNT());
    bench.resume(10);
    assert_eq!(bench.heard(), []);
    bench.tell(to_core::HALT, 1, 0);
    bench.run(20).unwrap();
    assert!(bench.mcu.cpu.halted());
}

/// DM tables 3-20 to 3-23.
#[test]
fn a_command_reads_and_writes_the_registers() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(X8, 0x1234_5678);
    assert_eq!((bench.read(X8), bench.mcu.cpu.x(S0)), (0x1234_5678, 0x1234_5678));
    bench.write(0x1000, 5);
    assert_eq!(bench.read(0x1000), 0);
    bench.write(MEPC, 0x100);
    assert_eq!(bench.read(MEPC), 0x100);
    for (scratch, value) in [(0x7B2, 0xAAAA_0001), (0x7B3, 0x5555_0002)] {
        bench.write(scratch, value);
        assert_eq!(bench.read(scratch), value);
    }
}

/// DS section 3.6.1.1 has an error for a register "that does not exist", but
/// the manuals have no such register, so a fault says it.
#[test]
fn a_command_for_a_register_that_the_core_lacks_is_refused() {
    for register in [0x1010, 0x1020, 0xC000] {
        let fault = Bench::halted(COUNT(), 10).command_try(READ | register, 0).unwrap_err();
        assert!(fault.contains("a register that the core does not have"), "{fault}");
    }
}

/// DS section 2.1 of the privileged architecture has marchid read-only, so
/// that a write raises an exception, which DM table 3-7 has as error 3.
#[test]
fn a_command_that_raises_an_exception_has_error_3() {
    let mut bench = Bench::halted(COUNT(), 10);
    assert_eq!(bench.command_try(WRITE | 0xF12, 0), Ok((None, 3)));
    assert_eq!(bench.read(0xF12), 0xDC68_D841);
}

/// DS section 4.8.2: "A debugger may write dpc to change where the hart
/// resumes."
#[test]
fn the_core_resumes_from_dpc() {
    let mut bench = Bench::halted(
        asm!(
            "
            j .
            li a1, 7
            j .
            "
        ),
        10,
    );
    bench.write(DPC, 2);
    bench.resume(10);
    assert_eq!(bench.mcu.cpu.x(A1), 7);
}

/// DM table 3-24, and section 3.1: a program ends with an EBREAK, which leaves
/// dpc and dcsr (DS section 4.1). The transfer comes first.
#[test]
fn a_command_runs_the_program_buffer_after_its_transfer() {
    let mut bench = Bench::halted(COUNT(), 10);
    let (dcsr, dpc) = (bench.read(DCSR), bench.read(DPC));
    bench.mcu.write(RAM + 4, Size::Word, 0x89AB_CDEF).unwrap();
    // lw x6,0(x5)
    bench.program(&[0x0002_A303, EBREAK]);
    assert_eq!(bench.command_try(WRITE | RUN | 0x1005, RAM + 4), Ok((None, 0)));
    assert_eq!(bench.read(0x1006), 0x89AB_CDEF);
    // Its read is from before the program. c.addi x8, 1 and c.ebreak.
    bench.write(X8, 3);
    bench.program(&[0x9002_0405]);
    assert_eq!(bench.command_try(READ | RUN | X8, 0), Ok((Some(3), 0)));
    assert_eq!(bench.read(X8), 4);
    // Without a transfer.
    assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
    assert_eq!(bench.read(X8), 5);
    assert_eq!((bench.read(DCSR), bench.read(DPC)), (dcsr, dpc));
}

/// DM section 3.1: "if the instruction fills 32 bytes, the debug module
/// automatically adds an "ebreak" instruction".
#[test]
fn a_full_program_buffer_needs_no_ebreak() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(X8, 0);
    // c.addi x8, 1, twice in each word.
    bench.program(&[0x0405_0405; 8]);
    assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
    assert_eq!(bench.read(X8), 16);
}

/// DS section 4.1 lets such instructions act as illegal ones. minichlink waits
/// for the flash with them, so the chip runs them.
#[test]
fn a_program_can_loop_in_its_buffer() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(X8, 5);
    bench.write(X10, 0);
    // c.addi x10, 2, then c.addi x8, -1, then c.bnez x8, -4, and c.ebreak.
    bench.program(&[0x147D_0509, 0x9002_FC75]);
    assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
    assert_eq!((bench.read(X8), bench.read(X10)), (0, 10));
}

/// A load and a store that a peripheral answers later.
#[test]
fn a_program_waits_for_a_slow_peripheral() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(X8, SLOW);
    // c.lw x10, 0(x8), c.sw x10, 0(x8)
    bench.program(&[0xC008_4008, EBREAK]);
    bench.tell(to_core::COMMAND, RUN, 0);
    bench.run(40).unwrap();
    assert_eq!(bench.heard(), []);
    bench.run(40).unwrap();
    assert_eq!(bench.heard(), [(from_core::DONE, 0)]);
    assert_eq!(bench.read(X10), 7);
}

/// DS section 4.1: exceptions "don't update any registers", "do end execution
/// of the Program Buffer", and the error is 3.
#[test]
fn an_exception_ends_a_program_with_error_3() {
    // An illegal instruction, and c.lw x10, 0(x8) from an odd address. Both
    // before c.addi x8, 1.
    for program in [[0xFFFF_FFFF, 0x9002_0405], [0x0405_4008, EBREAK]] {
        let mut bench = Bench::halted(COUNT(), 10);
        bench.write(X8, RAM + 1);
        bench.write(MCAUSE, 9);
        let dpc = bench.read(DPC);
        bench.program(&program);
        assert_eq!(bench.command_try(RUN, 0), Ok((None, 3)));
        let kept = [X8, MCAUSE, MEPC, DPC].map(|register| bench.read(register));
        assert_eq!(kept, [RAM + 1, 9, 0, dpc]);
    }
}

/// DS section 4.1: "The wfi instruction acts as a nop." QingKeV2 Processor
/// Manual V1.3 section 5.1: "it is not possible to enter any kind of Sleep
/// mode".
#[test]
fn wfi_is_a_nop_in_a_program() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.program(&[0x1050_0073, EBREAK]);
    assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
    assert!(!bench.mcu.cpu.sleeping());
}

/// No document has an address for the buffer, or what these do there.
#[test]
fn a_program_that_needs_an_address_is_refused() {
    let programs = [
        ([0x0000_0517, EBREAK], "AUIPC"),
        ([0x0000_8067, EBREAK], "JALR"),
        ([0x0080_00EF, EBREAK], "links"),
        ([0x0000_0073, EBREAK], "ECALL or MRET"),
        ([0x3020_0073, EBREAK], "ECALL or MRET"),
        // j .+64 and j .-4
        ([0x0400_006F, EBREAK], "leaving the program buffer"),
        ([0xFFDF_F06F, EBREAK], "leaving the program buffer"),
    ];
    for (program, what) in programs {
        let mut bench = Bench::halted(COUNT(), 10);
        bench.program(&program);
        let fault = bench.command_try(RUN, 0).unwrap_err();
        assert!(fault.contains(what), "{what}: {fault}");
    }
    // An instruction of 32 bits that starts in the last half-word.
    let mut bench = Bench::halted(COUNT(), 10);
    bench.program(&[0x0001_0001; 7]);
    bench.tell(to_core::PROGRAM, 7, 0x0073_0001);
    let fault = bench.command_try(RUN, 0).unwrap_err();
    assert!(fault.contains("leaving the program buffer"), "{fault}");
}

/// DM tables 3-12 and 3-14: with EBREAKM set, EBREAK enters the debug mode,
/// with cause 1 and dpc at the EBREAK. Without, it raises its exception.
#[test]
fn ebreak_is_a_breakpoint_once_ebreakm_is_set() {
    let elf = asm!(
        "
        li a0, 0x20
        csrw mtvec, a0
        nop
        nop
        ebreak
        li a1, 1
        j .
        .org 0x20
        li a1, 2
        j .
        "
    );
    let mut bench = Bench::new(elf);
    bench.halt();
    bench.write(DCSR, 1 << 15);
    bench.resume(40);
    assert_eq!(bench.heard(), [(from_core::RESUMED, 0), (from_core::HALTED, 0)]);
    assert_eq!(bench.read(DCSR), 0x4000_8043);
    let dpc = bench.read(DPC);
    assert_eq!(bench.mcu.read(dpc, Size::Half), Ok(0x9002));
    assert_eq!(bench.read(MEPC), 0);
    // Go on after it.
    bench.write(DPC, dpc + 2);
    bench.resume(10);
    assert_eq!(bench.mcu.cpu.x(A1), 1);

    let mut bench = Bench::new(elf);
    bench.run(40).unwrap();
    assert_eq!(bench.mcu.cpu.x(A1), 2);
}

/// DM tables 3-12 and 3-14: cause 4, and dpc at the "next instruction of the
/// current instruction", which for a jump is its target.
#[test]
fn a_single_step_runs_one_instruction() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(DPC, 0);
    bench.write(X10, 0);
    bench.write(DCSR, 1 << 2);
    for (dpc, count) in [(2, 1), (0, 1), (2, 2)] {
        bench.resume(20);
        assert_eq!(bench.heard(), [(from_core::RESUMED, 0), (from_core::HALTED, 0)]);
        assert_eq!((bench.read(DPC), bench.read(X10)), (dpc, count));
        assert_eq!(bench.read(DCSR), 0x4000_0107);
    }
}

/// An instruction that a slow peripheral answers is one too, and so is WFI,
/// which DS section 4.4 has "treated as nop".
#[test]
fn a_single_step_goes_over_an_instruction_that_waits() {
    let mut bench = Bench::halted(
        asm!(
            "
            j .
            lw a1, 0(a0)
            wfi
            li a1, 3
            "
        ),
        10,
    );
    bench.write(X10, SLOW);
    bench.write(DPC, 2);
    bench.write(DCSR, 1 << 2);
    bench.resume(50);
    assert_eq!((bench.read(DPC), bench.mcu.cpu.x(A1)), (4, 7));
    bench.resume(50);
    assert_eq!((bench.read(DPC), bench.mcu.cpu.x(A1)), (8, 7));
    bench.resume(50);
    assert_eq!((bench.read(DPC), bench.mcu.cpu.x(A1)), (10, 3));
}

/// DS section 4.4: "Debug Mode is re-entered immediately after the PC is
/// changed to the exception handler and the appropriate tval and cause
/// registers are updated."
#[test]
fn a_single_step_of_an_exception_ends_at_its_handler() {
    let mut bench = Bench::halted(
        asm!(
            "
            j .
            .org 4
            ecall
            .org 0x20
            j .
            "
        ),
        10,
    );
    bench.write(0x305, 0x20);
    bench.write(DPC, 4);
    bench.write(DCSR, 1 << 2);
    bench.resume(50);
    let registers = [DPC, MEPC, MCAUSE].map(|register| bench.read(register));
    assert_eq!(registers, [0x20, 4, 11]);
}

/// SysTick's interrupt is pending and enabled, with its handler at 0x40.
const PENDING: fn() -> &'static [u8] = || {
    asm!(
        "
        li a0, 0x40
        csrw mtvec, a0
        lui a0, 0xe000e
        li a1, 0x1000
        sw a1, 0x100(a0)
        lui a0, 0xe000f
        li a1, 60
        sw a1, 16(a0)
        li a1, 7
        sw a1, 0(a0)
        csrsi mstatus, 8
        1: nop
        j 1b
        .org 0x40
        li s0, 1
        j .
        "
    )
};

/// DS section 4.1: in the debug mode "all interrupts (including NMI) are
/// masked". DM table 3-12: without STEPIE, "Interrupts are disabled under
/// single-step debugging".
#[test]
fn an_interrupt_waits_until_the_core_runs() {
    let mut bench = Bench::halted(PENDING(), 40);
    bench.run(200).unwrap();
    assert!(bench.mcu.cpu.halted());
    bench.write(DCSR, 1 << 2);
    for _ in 0..3 {
        bench.resume(20);
        assert!(bench.read(DPC) < 0x40);
    }
    bench.write(DCSR, 0);
    bench.resume(20);
    assert_eq!(bench.mcu.cpu.x(S0), 1);
}

/// DM table 3-12: STOPTIME at 0 is "System timer running in Debug mode", and at
/// 1 "System timer stop in Debug mode".
#[test]
fn systick_stops_in_the_debug_mode_only_with_stoptime() {
    let elf = asm!(
        "
        lui a0, 0xe000f
        li a1, 5
        sw a1, 0(a0)
        1: lw a1, 8(a0)
        j 1b
        "
    );
    let count = |bench: &mut Bench| {
        // c.lw x8, 8(x10)
        bench.program(&[0x9002_4500]);
        assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
        bench.read(X8)
    };
    let mut bench = Bench::halted(elf, 20);
    let first = count(&mut bench);
    bench.run(1_000).unwrap();
    assert!(count(&mut bench) >= first + 1_000);
    bench.write(DCSR, 1 << 9);
    let first = count(&mut bench);
    bench.run(1_000).unwrap();
    assert_eq!(count(&mut bench), first);
    // c.li x8, 9 and c.sw x8, 8(x10)
    bench.program(&[0xC500_4425, EBREAK]);
    assert_eq!(bench.command_try(RUN, 0), Ok((None, 0)));
    bench.run(1_000).unwrap();
    assert_eq!(count(&mut bench), 9);
    bench.resume(30);
    let count = bench.mcu.cpu.x(A1);
    assert!((15..=39).contains(&count), "{count}");
}

/// DS section 4.3: "the hart must leave the stalled state, completing this
/// instruction's execution, and then enter Debug Mode".
#[test]
fn a_halt_ends_wfi() {
    let mut bench = Bench::halted(asm!("wfi\nli a1, 3\nj ."), 10);
    assert!(!bench.mcu.cpu.sleeping());
    assert_eq!(bench.read(DPC), 4);
    bench.resume(10);
    assert_eq!(bench.mcu.cpu.x(A1), 3);
}

/// DS section 4.5: with the halt request set as the core comes out of reset, it
/// enters the debug mode "before executing any instructions". DM table 3-12:
/// "101: Entering debug mode directly after microprocessor reset".
#[test]
fn a_core_halts_before_its_first_instruction_after_a_reset() {
    let mut bench = Bench::new(COUNT());
    bench.run(50).unwrap();
    bench.mcu.reset(Reset::Software).unwrap();
    bench.halt();
    assert_eq!(bench.mcu.cpu.x(A0), 0);
    assert_eq!((bench.read(DPC), bench.read(DCSR)), (0, 0x4000_0143));
}

#[test]
fn a_core_that_is_held_does_nothing() {
    let mut bench = Bench::new(COUNT());
    bench.tell(to_core::HOLD, 1, 0);
    bench.run(50).unwrap();
    let count = bench.mcu.cpu.x(A0);
    bench.run(50).unwrap();
    assert_eq!(bench.mcu.cpu.x(A0), count);
    bench.tell(to_core::HOLD, 0, 0);
    bench.run(50).unwrap();
    assert!(bench.mcu.cpu.x(A0) > count);
}

/// DM table 3-12 has the bit, but no document says whether an interrupt that
/// comes counts as the step. CH32V003RM V1.9 section 18.2.1 has the stop bits.
#[test]
fn what_the_debug_mode_lacks_is_refused_by_name() {
    let fault = Bench::halted(COUNT(), 10).command_try(WRITE | DCSR, 1 << 11).unwrap_err();
    assert!(fault.contains("STEPIE"), "{fault}");
    let fault = Bench::halted(COUNT(), 10).command_try(WRITE | 0x7C0, 1 << 8).unwrap_err();
    assert!(fault.contains("stopping a counter"), "{fault}");
    let mut bench = Bench::new(asm!("li a0, 0x100\ncsrw 0x7c0, a0\nj ."));
    bench.run(10).unwrap();
    bench.tell(to_core::HALT, 1, 0);
    let fault = bench.run(10).unwrap_err();
    assert!(fault.contains("DBGMCU_CR"), "{fault}");
}

/// No document says what halts a core whose clocks have stopped.
#[test]
fn halting_a_core_in_deep_sleep_is_refused() {
    let mut bench = Bench::new(asm!(
        "
        lui a0, 0xe000f
        li a1, 4
        sw a1, -0x2f0(a0)
        wfi
        j .
        "
    ));
    bench.run(50).unwrap();
    bench.tell(to_core::HALT, 1, 0);
    let fault = bench.run(10).unwrap_err();
    assert!(fault.contains("halting a core in deep sleep"), "{fault}");
}

/// DM table 3-12: XDEBUGVER, CAUSE, PRV and the reserved bits keep their
/// values. minichlink sets reserved ones.
#[test]
fn dcsr_keeps_what_cannot_be_written() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(DCSR, 0x0FFF_F7FC);
    assert_eq!(bench.read(DCSR), 0x4000_92C7);
}

/// A fault that stops the run keeps its name in the debug mode.
#[test]
fn a_program_that_reaches_no_memory_stops_the_run() {
    let mut bench = Bench::halted(COUNT(), 10);
    bench.write(X8, 0x6000_0000);
    bench.program(&[0x9002_4008]);
    let fault = bench.command_try(RUN, 0).unwrap_err();
    let expected = ComponentFault::BadDataAddress { addr: 0x6000_0000 }.to_string();
    assert!(fault.contains(&expected), "{fault}");
}
