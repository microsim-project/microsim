//! The generic chip in a simulation, with test peripherals: an LED register
//! that drives a net, one that answers slowly, one that requests an interrupt
//! after a while, and one without a model. The clock runs at 1 MHz, so a cycle
//! is a microsecond.

use microsim_core::chip::{BuildError, SecondCore, Wiring};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Peripheral, Reset};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};

use super::mcu::{Builder, Config, Describe, Mcu, Standalone};
use crate::Size;

const RAM: u32 = 0x2000_0000;
const LED: u32 = 0x4000_0000;
const NO_MODEL: u32 = 0x4000_1000;
/// Where the LED answers with an error of the bus.
const REFUSED: u32 = LED + 0x10;
const ALARM: u32 = 0x4000_2000;
const SLOW: u32 = 0x4000_3000;
/// Where code runs from a peripheral.
const EXTERNAL: u32 = 0x1000_0000;

/// The interrupt line of the alarm.
const ALARM_IRQ: u32 = 21;

const RA: usize = 1;
const SP: usize = 2;
const S0: usize = 8;
const S1: usize = 9;
const A0: usize = 10;
const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!($text)
    };
}

/// A chip that a closure describes, adding the nets and drivers of its
/// peripherals to the chip's component.
struct Described<F>(F);

impl<F> Describe for Described<F>
where
    F: FnOnce(&mut sim::Builder) -> Builder + Send + 'static,
{
    fn describe(self: Box<Self>, sim: &mut sim::Builder, _: Wiring) -> Result<Builder, BuildError> {
        Ok((self.0)(sim))
    }
}

struct Led {
    driver: DriverId,
    value: u32,
}

impl MemoryMapped for Led {
    fn read(&mut self, addr: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        match addr {
            REFUSED => Err(PeripheralFault::BadDataAddress { addr }),
            _ => Ok(self.value),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if addr == REFUSED {
            return Err(PeripheralFault::BadDataAddress { addr });
        }
        self.value = value;
        cx.drive(self.driver, if value & 1 != 0 { Drive::High } else { Drive::Low });
        Ok(())
    }
}

impl Peripheral for Led {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.value = 0;
        cx.drive(self.driver, Drive::HighZ);
        Ok(())
    }
}

struct NoModel;

impl MemoryMapped for NoModel {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(no_model())
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(no_model())
    }
}

impl Peripheral for NoModel {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

fn no_model() -> PeripheralFault {
    PeripheralFault::NoModel { register: Some("CTRL".into()), offset: 0 }
}

/// Registers that take 25 cycles to answer. A read reads the cycle of the
/// answer.
#[derive(Clone, Default)]
struct SlowRegs;

impl MemoryMapped for SlowRegs {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        cx.defer()
    }
}

impl Registers for SlowRegs {}

async fn answer_slowly(cx: Cx<SlowRegs>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(25).await;
        cx.answer(access, Ok(cx.now() as u32));
    }
}

/// A memory that takes 25 cycles for a word, which it then holds.
#[derive(Clone, Default)]
struct External {
    code: Vec<u32>,
    held: Option<u32>,
}

/// The code in the external memory: it counts in a0 and a1, and stops.
fn external_code() -> Vec<u32> {
    let elf = asm!("addi a0, a0, 1\naddi a0, a0, 1\nlw a1, 0(ra)\n1: j 1b\n.balign 4");
    let code = elf_parse(elf, EM_RISCV).unwrap().remove(0).data;
    code.chunks(4).map(|word| u32::from_le_bytes(word.try_into().unwrap())).collect()
}

impl MemoryMapped for External {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        Ok(addr)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(no_model())
    }

    fn peek(&self, addr: u32, size: Size, _: &PeekCx) -> Option<u32> {
        let held = self.held.filter(|&held| held == addr & !3)?;
        let word = self.code[(held - EXTERNAL) as usize / 4] >> (8 * (addr & 3));
        Some(if size == Size::Half { word & 0xFFFF } else { word })
    }
}

impl Registers for External {}

async fn external_answer(cx: Cx<External>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(25).await;
        let word = cx.regs(|external| {
            external.held = Some(access.addr);
            external.code.get((access.addr - EXTERNAL) as usize / 4).copied().unwrap_or(0)
        });
        cx.answer(access, Ok(word));
    }
}

/// A write of n requests [`ALARM_IRQ`] after n cycles, and one of 0 takes the
/// request back.
#[derive(Clone, Default)]
struct Alarm {
    due: Option<u64>,
}

impl MemoryMapped for Alarm {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.due = (value != 0).then_some(cx.cycle + u64::from(value));
        Ok(())
    }
}

impl Registers for Alarm {
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.due.is_some_and(|due| cycle >= due)) << ALARM_IRQ
    }
}

/// Wakes the chip when the alarm is due.
async fn ring(cx: Cx<Alarm>) {
    loop {
        match cx.regs(|alarm| alarm.due).filter(|&due| due > cx.now()) {
            Some(due) => cx.until(due).await,
            None => cx.written().await,
        }
    }
}

/// Memory only: 4 kB at 0, where the core starts, and 4 kB of RAM with
/// exclusive support.
fn plain() -> Builder {
    let core = super::Config { reset_vector: 0, mtvec_reset: 0, hart_id: 0, irqs: 52 };
    let mut config = Config::new(core);
    config.exclusive = Some(RAM..=RAM + 0xFFF);
    config.code = vec![EXTERNAL..=EXTERNAL + 0xFFF, NO_MODEL..=NO_MODEL + 3];
    config.user_unmodelled = Some("a U-mode access to a peripheral");
    config.user_refused.push(EXTERNAL + 0x800..=EXTERNAL + 0xFFF);
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", 0, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    builder
}

/// The chip with the peripherals, and a program in its flash, reset. Returns it
/// and the LED's net.
fn chip(elf: &[u8]) -> (Standalone, NetId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let mut builder = plain();
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral("UART", NO_MODEL, NO_MODEL + 3, NoModel);
        builder.peripheral("ALARM", ALARM, ALARM + 3, Async::new(Alarm::default(), ring));
        builder.peripheral("SLOW", SLOW, SLOW + 0xF, Async::new(SlowRegs, answer_slowly));
        let external = External { code: external_code(), ..External::default() };
        let external = Async::new(external, external_answer);
        builder.peripheral("EXTERNAL", EXTERNAL, EXTERNAL + 0xFFF, external);
        builder.pad("LED", net);
        builder
    });
    let id = Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    let net = mcu.pad("LED").unwrap();
    (mcu, net)
}

/// The chip after it ran the program to its `j .`.
fn run(elf: &[u8]) -> Standalone {
    let mut mcu = chip(elf).0;
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    mcu
}

/// The fault `fault` in the chip.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("TEST".into()) };
    Fault::Component { component, fault }
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

/// A write to a peripheral takes effect at the end of the store's cycle, which
/// for one that waited for a load is a cycle later.
#[test]
fn a_peripheral_write_takes_effect_at_the_end_of_its_cycle() {
    let (mut mcu, led) = chip(asm!(
        "
        lui a0, 0x40000
        lui a2, 0x20000
        li a1, 1
        sw a1, 0(a0)
        sw a0, 0(a2)
        lw a0, 0(a2)
        sw zero, 0(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // The first store is in cycle 3, and the last in 6 and 7, waiting for the
    // load in 5.
    let history = mcu.nets().history(led);
    assert_eq!(history[history.len() - 2..], [(us(4), Level::High), (us(8), Level::Low)]);
}

#[test]
fn an_instruction_waits_for_a_peripheral_that_answers_later() {
    let mcu = run(asm!(
        "
        csrw mcountinhibit, zero
        lui a3, 0x40003
        csrr a0, mcycle
        lw a2, 0(a3)
        sw a2, 0(a3)
        csrr a1, mcycle
        j .
        "
    ));
    // The load's access is in cycle 3, and the answer comes at 28.
    assert_eq!(mcu.cpu.x(A2), 28);
    // Each takes its cycle and the 25 that it waits. mcycle counts on.
    assert_eq!(mcu.cpu.x(A1) - mcu.cpu.x(A0), 1 + 2 * 26);
}

/// A push or pop waits for each of its accesses, and goes on in the cycle
/// after the answer.
///
/// RP2350 datasheet f6dffdf503a8, table 386: it takes a cycle and one
/// for each register, when nothing waits.
#[test]
fn a_push_and_a_pop_wait_for_a_peripheral_that_answers_later() {
    let mcu = run(asm!(
        "
        csrw mcountinhibit, zero
        lui sp, 0x40003
        addi sp, sp, 16
        csrr a0, mcycle
        cm.push {ra, s0}, -16
        cm.pop {ra, s0}, 16
        csrr a1, mcycle
        j .
        "
    ));
    // The pop's loads are 26 cycles apart.
    assert_eq!(mcu.cpu.x(S0) - mcu.cpu.x(RA), 26);
    assert_eq!(mcu.cpu.x(SP), SLOW + 16);
    assert_eq!(mcu.cpu.x(A1) - mcu.cpu.x(A0), 1 + 2 * (1 + 2 * 26));
}

/// A load or store where the chip has nothing is a bus error, which raises an
/// access fault exception: cause 5 or 7.
///
/// RP2350 datasheet f6dffdf503a8, table 378.
#[test]
fn an_access_where_nothing_is_raises_an_access_fault() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a5, 0x50000
        lw a0, 0(a5)
        c.nop
        mv s0, a1
        mv s1, a2
        sb a0, 3(a5)
        c.nop
        j .
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        addi a3, a2, 4
        csrw mepc, a3
        mret
        "
    ));
    assert_eq!((mcu.cpu.x(S0), mcu.cpu.x(S1)), (5, 0x10));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (7, 0x18));
}

/// A jump to where the chip has nothing that runs code raises the instruction
/// access fault exception, cause 1. A peripheral is such a place.
///
/// RP2350 datasheet f6dffdf503a8, table 378, and section 2.2.4: "Instruction
/// fetch will always fail."
#[test]
fn a_jump_to_a_peripheral_or_nothing_raises_the_instruction_access_fault() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        la ra, 1f
        lui a0, 0x40000
        jr a0
    1:  mv s0, a1
        mv s1, a2
        la ra, 2f
        lui a0, 0x50000
        jr a0
    2:  j .
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        csrw mepc, ra
        mret
        "
    ));
    assert_eq!((mcu.cpu.x(S0), mcu.cpu.x(S1)), (1, LED));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (1, 0x5000_0000));
}

/// A peripheral can answer with an error of the bus too, which traps as one at
/// an address with nothing does.
#[test]
fn a_peripheral_that_refuses_an_access_raises_the_access_fault() {
    let mcu = run(asm!(
        "
        .option norvc
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x40000
        lw a1, 16(a0)
        mv s0, a1
        sw zero, 16(a0)
        mv s1, a1
        j .
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        addi a2, a2, 4
        csrw mepc, a2
        mret
        "
    ));
    assert_eq!((mcu.cpu.x(S0), mcu.cpu.x(S1)), (5, 7));
}

/// A peripheral without a model stops the run with its name, and does not trap
/// as a bus error does.
#[test]
fn a_peripheral_without_a_model_stops_the_run() {
    for elf in [asm!("lui a0, 0x40001\nlw a1, 0(a0)"), asm!("lui a0, 0x40001\nsw a1, 0(a0)")] {
        let fault = ComponentFault::Peripheral { peripheral: "UART".into(), fault: no_model() };
        assert_eq!(chip(elf).0.run(10), Err(in_u1(fault)));
    }
}

/// Code in a peripheral without a model stops the run once it would execute,
/// and not when the frontend fetches ahead into it.
#[test]
fn code_in_a_peripheral_without_a_model_stops_the_run() {
    let (mut mcu, _) = chip(asm!("lui a0, 0x40001\njr a0"));
    let fault = ComponentFault::Peripheral { peripheral: "UART".into(), fault: no_model() };
    assert_eq!(mcu.run(10), Err(in_u1(fault)));
}

/// Code runs from a peripheral that takes time to answer: each of its words
/// holds the core up once. The jump to itself at the end halts the chip there
/// too.
#[test]
fn code_runs_from_a_peripheral_that_answers_slowly() {
    let mcu = run(asm!("lui a0, 0x10000\nli ra, 0x20000000\njr a0"));
    assert_eq!(mcu.cpu.x(A0), EXTERNAL + 2);
    assert_eq!(mcu.cpu.pc, EXTERNAL + 8);
    // Three words, and no more than a few cycles for each instruction.
    assert!((75..90).contains(&mcu.cpu.now()), "{}", mcu.cpu.now());
}

/// Code in U-mode runs from such a peripheral and loads from it, where the
/// chip's filter has no model for the others.
#[test]
fn u_mode_reaches_a_peripheral_that_code_runs_from() {
    let mcu = run(asm!(
        "
        # Let U-mode reach everything.
        li a0, 0x1f
        csrw pmpcfg0, a0
        li a0, -1
        csrw pmpaddr0, a0
        li a0, 0x1800
        csrc mstatus, a0
        lui a0, 0x10000
        csrw mepc, a0
        lui ra, 0x10000
        mret
        "
    ));
    let word = external_code()[0];
    assert_eq!((mcu.cpu.x(A0), mcu.cpu.x(A1)), (EXTERNAL + 2, word));
}

/// An illegal instruction is a finding, and with that allowed it only traps.
#[test]
fn an_illegal_instruction_is_a_finding() {
    let elf = asm!(
        "
        la t0, trap
        csrw mtvec, t0
        unimp
        .p2align 2
    trap:
        csrr a1, mcause
        csrr a2, mepc
        j .
        "
    );
    let (mut mcu, _) = chip(elf);
    let stopped = mcu.run(100);
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) = stopped
    else {
        panic!("no finding")
    };
    assert_eq!((kind, by), (FindingKind::IllegalInstruction, "a Hazard3"));
    let (mut mcu, _) = chip(elf);
    mcu.sim.allow(FindingKind::IllegalInstruction);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (2, 0xC));
    assert_eq!(mcu.sim.findings().len(), 1);
}

/// A peripheral's interrupt line is the core's external interrupt of the same
/// number, which wakes it from WFI and which it takes with mstatus.MIE set.
///
/// RP2350 datasheet f6dffdf503a8, sections 3.8.4.2 and 3.8.6.1.
#[test]
fn a_peripherals_interrupt_wakes_the_core_and_enters_its_handler() {
    let mut mcu = chip(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        csrw mcountinhibit, zero
        lui a0, 0x40002
        # MEIEA: interrupts 16 to 31, the window 1, of which 21 is bit 5.
        lui a1, 0x200
        addi a1, a1, 1
        csrs 0xbe0, a1
        lui a1, 1
        addi a1, a1, -2048
        csrw mie, a1
        li a1, 100
        sw a1, 0(a0)
        csrr s0, mcycle
        wfi
        csrr s1, mcycle
        csrsi mstatus, 8
        c.nop
        j .
        .p2align 2
    trap:
        csrr a2, mcause
        csrr a4, 0xbe4 # MEINEXT
        sw zero, 0(a0)
        j .
        "
    ))
    .0;
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A2), 1 << 31 | 11, "the external interrupt");
    assert_eq!(mcu.cpu.x(A4), ALARM_IRQ << 2);
    let slept = mcu.cpu.x(S1) - mcu.cpu.x(S0);
    assert!((99..=103).contains(&slept), "slept for {slept} cycles");
}

/// An interrupt ends a jump to itself, whose turns mcycle and minstret count
/// though the chip skips them.
#[test]
fn the_counters_count_a_jump_to_itself() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a0, 0x40002
        lui a1, 0x200
        addi a1, a1, 1
        csrs 0xbe0, a1
        lui a1, 1
        addi a1, a1, -2048
        csrw mie, a1
        csrsi mstatus, 8
        li a1, 1000
        csrw mcountinhibit, zero
        sw a1, 0(a0)
        .p2align 2
        j .
        .p2align 2
    trap:
        csrr a2, mcycle
        csrr a3, minstret
        sw zero, 0(a0)
        j .
        "
    ));
    let (cycles, retired) = (mcu.cpu.x(A2), mcu.cpu.x(A3));
    assert!((1000..1010).contains(&cycles), "{cycles} cycles");
    // Two cycles for each turn. RP2350 datasheet f6dffdf503a8, table 381.
    assert!((499..=506).contains(&retired), "{retired} retired");
}

/// LR.W and SC.W succeed, and an AMO runs, where the chip has exclusive
/// support. Elsewhere SC.W fails and an AMO raises the store/AMO access fault
/// exception.
///
/// RP2350 datasheet f6dffdf503a8, sections 2.1.6.2 and 3.8.1.13.
#[test]
fn exclusive_accesses_succeed_only_where_the_chip_supports_them() {
    let mcu = run(asm!(
        "
        la t0, trap
        csrw mtvec, t0
        lui a5, 0x20000
        li a0, 5
        lr.w a1, (a5)
        sc.w a1, a0, (a5)
        amoadd.w a2, a0, (a5)
        lw a3, 0(a5)
        lui a5, 0x40000
        lr.w a4, (a5)
        sc.w a4, a0, (a5)
        lui a5, 0x40003
        amoadd.w s0, a0, (a5)
    trap:
        csrr s0, mcause
        j .
        "
    ));
    let x = |n| mcu.cpu.x(n);
    assert_eq!((x(A1), x(A2), x(A3)), (0, 5, 10));
    assert_eq!((x(A4), x(S0)), (1, 7));
}

/// h3.unblock's signal goes back to the core that sent it, so that its next
/// h3.block falls through.
///
/// RP2350 datasheet f6dffdf503a8, section 3.4.
#[test]
fn an_unblock_signal_comes_back_to_the_core() {
    let mcu = run(asm!(
        "
        slt x0, x0, x1
        slt x0, x0, x0
        li a0, 1
        j .
        "
    ));
    assert_eq!(mcu.cpu.x(A0), 1);
}

/// A U-mode access to a peripheral stops the run where the chip's filter for it
/// has no model, and one to memory does not.
#[test]
fn a_u_mode_access_to_a_peripheral_stops_the_run() {
    let (mut mcu, _) = chip(asm!(
        "
        li a0, 0x1800
        csrc mstatus, a0
        li a0, 0x1f
        csrw pmpcfg0, a0
        li a0, -1
        csrw pmpaddr0, a0
        la a0, 1f
        csrw mepc, a0
        mret
    1:  lui a0, 0x20000
        sw a0, 0(a0)
        lw a1, 0(a0)
        lui a0, 0x40000
        lw a2, 0(a0)
        "
    ));
    let fault = ComponentFault::Unmodelled { what: "a U-mode access to a peripheral" };
    assert_eq!(mcu.run(100), Err(in_u1(fault)));
    assert_eq!(mcu.cpu.x(A1), RAM);
}

/// What the chip refuses to U-mode is a bus error, for loads, stores and
/// fetches: exceptions 5, 7 and 1 in mcause. M-mode reaches it.
#[test]
fn what_the_chip_refuses_to_u_mode_is_an_access_fault() {
    let mcu = run(asm!(
        "
        .option norvc
        la t0, trap
        csrw mtvec, t0
        li t0, 0x1f
        csrw pmpcfg0, t0
        li t0, -1
        csrw pmpaddr0, t0
        lui a3, 0x10001
        addi a3, a3, -2048
        li a0, 0
        lw a2, 0(a3)
        # It did not trap.
        mv a1, a0
        li t0, 0x1800
        csrc mstatus, t0
        la t0, 1f
        csrw mepc, t0
        mret
    1:  lw a2, 0(a3)
        sw a2, 0(a3)
        jr a3
        .p2align 2
    trap:
        csrr t0, mcause
        slli a0, a0, 4
        or a0, a0, t0
        csrr t1, mepc
        addi t1, t1, 4
        csrw mepc, t1
        li t2, 1
        beq t0, t2, 1f
        mret
    1:  j .
        "
    ));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A0)), (0, 0x571));
}

/// Why the chip that `builder` describes is refused.
fn refused(builder: Builder) -> String {
    match Standalone::new(builder) {
        Err(BuildError::Config { why, .. }) => why,
        Err(other) => panic!("refused with {other}"),
        Ok(_) => panic!("the chip is built"),
    }
}

#[test]
fn a_chip_without_memory_at_the_reset_vector_is_refused() {
    let core = super::Config { reset_vector: 0x7DFC, mtvec_reset: 0, hart_id: 0, irqs: 52 };
    let builder = Builder::new("TEST", Config::new(core), 1_000_000);
    assert_eq!(refused(builder), "the core starts at 0x00007dfc, where there is no memory");
}

#[test]
fn a_second_core_and_one_that_is_heard_are_refused() {
    let mut builder = plain();
    builder.second_core(SecondCore::default());
    assert_eq!(refused(builder), "a second core is not modelled for a Hazard3");
    let mut builder = plain();
    let hearer = builder.unmapped("HEARER", Async::new(SlowRegs, answer_slowly));
    builder.hears_core(hearer);
    assert_eq!(refused(builder), "a peripheral hears the core, but a Hazard3 tells it nothing");
}
