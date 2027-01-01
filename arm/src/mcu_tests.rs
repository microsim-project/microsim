//! The generic chip in a simulation, with two test peripherals: an LED
//! register that drives a net, and an async timer that raises IRQ 0.
//! The clock runs at 1 MHz, so a cycle is a microsecond.

use std::sync::{Arc, Mutex};

use microsim_asm::thumb_asm;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{
    Allowed, Block, BusCx, Guard, MemoryMapped, MemoryRequest, Partition, PeekCx, Peripheral,
    Reset, Rights,
};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_ARM, Segment, elf_parse};

use crate::exception_tests::label;
use crate::mcu::{Builder, Describe, Mcu, Standalone};
use crate::{Config, Size, v7m, v8m};

/// `fault`, raised by the peripheral `peripheral`, as the chip names it.
pub(crate) fn in_peripheral(peripheral: &str, fault: PeripheralFault) -> ComponentFault {
    ComponentFault::Peripheral { peripheral: peripheral.into(), fault }
}

/// The fault `fault` in U1, the chip "TEST" that most tests build.
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("TEST".into()) };
    Fault::Component { component, fault }
}

/// A chip that a closure describes, adding the nets and drivers of its
/// peripherals to the chip's component.
pub(crate) struct Described<F>(pub(crate) F);

impl<K, F> Describe<K> for Described<F>
where
    K: Send + 'static,
    F: FnOnce(&mut sim::Builder) -> Builder<K> + Send + 'static,
{
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        _: Wiring,
    ) -> Result<Builder<K>, BuildError> {
        Ok((self.0)(sim))
    }
}

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const LED: u32 = 0x4000_0000;
const TIMER: u32 = 0x4000_1000;
const CLOCK: u32 = 0x4000_2000;
const SLOW: u32 = 0x4000_3000;
const COPY: u32 = 0x4000_4000;
const CODE: u32 = 0x1000_0000;
const SLOW_CODE: u32 = 0x1100_0000;
const PEEKED_CODE: u32 = 0x1200_0000;

/// A program that spins in `B .`.
const B_SELF: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        b .
    "
);

/// SysTick, started by the stores, toggles the LED in r4 from its handler
/// while `main` sleeps in WFI.
const SYSTICK_TOGGLES_THE_LED: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .org 4 * 15 // SysTick
        .word toggle
        .org 0x100
        .thumb_func
    main:
        str r3, [r2]
        str r1, [r0]
    sleep:
        wfi
        b sleep
        .thumb_func
    toggle:
        movs r6, #1
        eors r5, r6
        str r5, [r4]
        bx lr
    "
);

struct Led {
    driver: DriverId,
    value: u32,
}

impl MemoryMapped for Led {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.value)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.value = value;
        cx.drive(self.driver, if value & 1 != 0 { Drive::High } else { Drive::Low });
        Ok(())
    }
}

impl Peripheral for Led {
    fn poll(&mut self, _: &mut BusCx) {}

    /// Off, and the pin let go, as at power-on.
    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.value = 0;
        cx.drive(self.driver, Drive::HighZ);
        Ok(())
    }
}

/// Writing a frequency in hertz switches the chip's clock to it, as a
/// clock controller does. The peripherals share how often it did.
struct ClockControl;

impl MemoryMapped for ClockControl {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(cx.clock.hz() as u32)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        cx.frequency_set(cx.cycle, u64::from(value));
        *cx.shared_mut::<u32>() += 1;
        Ok(())
    }
}

impl Peripheral for ClockControl {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Ok(())
    }
}

/// A register that takes 25 cycles to answer: it defers every access,
/// and its function answers. A read reads the cycle of the answer.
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

/// A program outside memory, which the core fetches through the bus:
///
/// ```text
/// 0:  bl 4        F000 F800
/// 4:  str r1, [r3]     6019
/// 6:  b .              E7FE
/// ```
///
/// Reading after the program is a fault. If `slow`, a fetch is answered
/// 25 cycles later. If `peeks`, the code can be read ahead.
#[derive(Clone)]
struct Code {
    slow: bool,
    peeks: bool,
}

impl Code {
    const HALVES: [u16; 4] = [0xF000, 0xF800, 0x6019, 0xE7FE];

    fn half(addr: u32) -> Result<u32, PeripheralFault> {
        let half = Self::HALVES.get((addr & 0xF) as usize / 2);
        let after = PeripheralFault::Unmodelled { what: "code after the program" };
        half.map(|&half| half.into()).ok_or(after)
    }
}

impl MemoryMapped for Code {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        assert_eq!(size, Size::Half, "a fetch reads a halfword");
        if self.slow {
            cx.defer()?;
        }
        Self::half(addr)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a write to the code" })
    }

    fn peek(&self, addr: u32, _: Size, _: &PeekCx) -> Option<u32> {
        if self.peeks { Self::half(addr).ok() } else { None }
    }
}

impl Registers for Code {}

async fn answer_fetches_slowly(cx: Cx<Code>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(25).await;
        let half = Code::half(access.addr);
        cx.answer(access, half);
    }
}

/// Writing 1 starts a count of 100 cycles, after which it requests IRQ 0
/// until 0 is written.
#[derive(Clone, Default)]
pub(crate) struct TimerRegs {
    start: bool,
    flag_at: Option<u64>,
}

impl MemoryMapped for TimerRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(u32::from(self.flag_at.is_some()))
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & 1 != 0 {
            self.start = true;
        } else {
            self.flag_at = None;
        }
        Ok(())
    }
}

impl Registers for TimerRegs {
    /// A flag raised at one edge requests its interrupt from the next.
    fn interrupts(&self, cycle: u64) -> u64 {
        u64::from(self.flag_at.is_some_and(|at| cycle > at))
    }
}

pub(crate) async fn count(cx: Cx<TimerRegs>) {
    loop {
        while !cx.regs(|regs| std::mem::take(&mut regs.start)) {
            cx.written().await;
        }
        cx.clocks(100).await;
        let now = cx.now();
        cx.regs(|regs| regs.flag_at = Some(now));
    }
}

/// A bus master that copies a word: writing the address to copy from to
/// its first register, then the address to copy to to its second, starts
/// it. It reads at once, and writes 10 cycles later.
#[derive(Clone, Default)]
struct CopyRegs {
    from: u32,
    to: Option<u32>,
}

impl MemoryMapped for CopyRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a read of the copier" })
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match addr - COPY {
            0 => self.from = value,
            _ => self.to = Some(value),
        }
        Ok(())
    }
}

impl Registers for CopyRegs {}

async fn copy(cx: Cx<CopyRegs>) {
    loop {
        let (from, to) = loop {
            if let Some(to) = cx.regs(|regs| regs.to.take()) {
                break (cx.regs(|regs| regs.from), to);
            }
            cx.written().await;
        };
        let word = cx.bus_read(from, Size::Word).await.expect("the copier reads");
        cx.clocks(10).await;
        cx.bus_write(to, Size::Word, word).await.expect("the copier writes");
    }
}

/// Reset logic that takes the core's requests for a reset, and holds the
/// chip in reset for 10 cycles.
#[derive(Clone, Default)]
struct ResetLogic;

impl MemoryMapped for ResetLogic {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a read of the reset logic" })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a write to the reset logic" })
    }
}

impl Registers for ResetLogic {
    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        cx.hold_in_reset(Reset::Software);
        true
    }
}

async fn release_after_10_cycles(cx: Cx<ResetLogic>) {
    if let Some((Reset::Software, at)) = cx.last_reset() {
        cx.until(at + 10).await;
        cx.access(|_, bus| bus.reset_release());
    }
    std::future::pending::<()>().await;
}

/// A chip with the LED and the timer, and a program from `thumb_asm!` in
/// its flash, reset. Returns it and the LED's net.
fn chip(elf: &[u8]) -> (Standalone, NetId) {
    chip_with(elf, false)
}

/// The chip of [`chip`], with [`ResetLogic`] if `reset_logic`.
fn chip_with(elf: &[u8], reset_logic: bool) -> (Standalone, NetId) {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
        builder.peripheral("CLOCK", CLOCK, CLOCK + 3, ClockControl);
        builder.peripheral("SLOW", SLOW, SLOW + 3, Async::new(SlowRegs, answer_slowly));
        builder.peripheral("COPY", COPY, COPY + 7, Async::new(CopyRegs::default(), copy));
        for (name, base, slow, peeks) in [
            ("CODE", CODE, false, false),
            ("SLOW_CODE", SLOW_CODE, true, false),
            ("PEEKED_CODE", PEEKED_CODE, false, true),
        ] {
            let code = Code { slow, peeks };
            builder.peripheral(name, base, base + 15, Async::new(code, answer_fetches_slowly));
        }
        if reset_logic {
            builder.unmapped("RESET", Async::new(ResetLogic, release_after_10_cycles));
        }
        builder.pad("LED", net);
        builder.shared(0u32);
        builder
    });
    let id = Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let net = mcu.pad("LED").unwrap();
    (mcu, net)
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

#[test]
fn a_peripheral_write_takes_effect_at_the_end_of_its_cycle() {
    let (mut mcu, led) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0]
            b .
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (LED, 1);
    mcu.step().unwrap();
    // STR takes cycles 0 and 1; its access is in cycle 1 and takes effect
    // at the edge that ends it.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(2), Level::High)));
}

#[test]
fn an_instruction_waits_for_a_peripheral_that_answers_later() {
    let (mut mcu, led) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r2, [r0]
            str r1, [r3]
            b .
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[3]) = (SLOW, 1, LED);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // LDR takes cycles 0 and 1, and its access is in cycle 1. The answer
    // comes 25 cycles later, and the instruction ends a cycle after that.
    assert_eq!(mcu.cpu.r[2], 26);
    // What follows is that much later too: the STR starts at cycle 27,
    // and its write takes effect at the end of its second cycle.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(29), Level::High)));
}

#[test]
fn a_run_can_end_while_an_instruction_waits_for_its_answer() {
    let (mut mcu, _) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r2, [r0]
            b .
        "
    ));
    mcu.cpu.r[0] = SLOW;
    assert_eq!(mcu.run_until(us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.now(), us(10));
    assert_eq!(mcu.cpu.r[2], 0);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 26);
}

#[test]
fn a_write_can_be_answered_later_too() {
    let (mut mcu, led) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0]
            str r1, [r3]
            b .
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[3]) = (SLOW, 1, LED);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // The first STR's write is at the end of cycle 1 and answered 25
    // cycles later, so the second starts at cycle 27.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(29), Level::High)));
}

/// The core's own timer does not end the wait: its interrupt is taken
/// once the instruction is over.
#[test]
fn an_interrupt_that_falls_due_during_the_wait_is_taken_after_the_instruction() {
    let (mut mcu, led) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 15 // SysTick
            .word tick
            .org 0x100
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            ldr r6, [r5]
            b .
            .thumb_func
        tick:
            str r1, [r4]
            bx lr
        "
    ));
    // SysTick every 10 cycles.
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (0xE000_E010, 0b111, 0xE000_E014, 9);
    (mcu.cpu.r[4], mcu.cpu.r[5]) = (LED, SLOW);
    assert_eq!(mcu.run(100), Ok(Stop::Deadline));
    // The LDR starts at cycle 4, and its access in cycle 5 is answered at
    // cycle 30. It ends a cycle later.
    assert_eq!(mcu.cpu.r[6], 30);
    let lit = mcu.nets().history(led).iter().find(|&&(_, level)| level == Level::High).unwrap().0;
    // Entry takes 15 cycles, and the handler's STR ends 2 cycles later.
    assert_eq!(lit, us(31 + 15 + 2));
}

#[test]
fn a_reset_ends_the_wait_for_an_answer() {
    let (mut mcu, _) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r2, [r0]
            b .
        "
    ));
    mcu.cpu.r[0] = SLOW;
    assert_eq!(mcu.run_until(us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!(mcu.cycles(), 10);
    mcu.cpu.r[0] = SLOW;
    // The program starts again, and its read is answered 25 cycles after
    // it asks, in cycle 11.
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 36);
}

/// Counts its starts in RAM, and asks for a reset through AIRCR.SYSRESETREQ
/// until it has started three times.
const RESETS_ITSELF_TWICE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r0, =0x20000000
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #3
        beq done
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        str r3, [r2]
        str r3, [r0]
    done:
        b .
    "
);

/// How often [`RESETS_ITSELF_TWICE`] started, from the first word of RAM.
fn starts(mcu: &Standalone) -> u32 {
    let ram = mcu.mem.region("ram").unwrap();
    u32::from_le_bytes(ram[..4].try_into().unwrap())
}

/// A reset request is served between instructions: the instruction after
/// the write does not run.
///
/// DDI 0419E section B1.5.16: "Setting the AIRCR.SYSRESETREQ control bit to 1
/// requests a reset by an external system resource. The system components
/// that are reset by this request are IMPLEMENTATION DEFINED." The chip's
/// reset logic decides, here by holding the chip for 10 cycles. The section
/// adds that the reset need not take place immediately. The model has it
/// take place before the next instruction.
#[test]
fn a_reset_request_restarts_the_program_once_the_chip_takes_it() {
    let (mut mcu, _) = chip_with(RESETS_ITSELF_TWICE, true);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(starts(&mcu), 3);
}

/// A chip whose reset logic does not take the request faults, rather than
/// going on as if nothing had been asked.
#[test]
fn a_reset_request_that_no_peripheral_takes_is_unmodelled() {
    let (mut mcu, _) = chip(RESETS_ITSELF_TWICE);
    assert_eq!(
        mcu.run(1_000),
        Err(in_u1(ComponentFault::Unmodelled {
            what: "a system reset request (AIRCR.SYSRESETREQ)"
        }))
    );
    assert_eq!(starts(&mcu), 1);
}

/// Refused before anything happens: the peripheral's function hears
/// nothing of it, and a wait of the core's goes on.
#[test]
fn only_the_core_can_wait_for_an_answer() {
    let (mut mcu, _) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r2, [r0]
            b .
        "
    ));
    mcu.cpu.r[0] = SLOW;
    let what = "an access from outside the core that is answered later";
    let refused = Err(in_u1(in_peripheral("SLOW", PeripheralFault::Unmodelled { what })));
    assert_eq!(mcu.read(SLOW, Size::Word), refused);
    assert_eq!(mcu.run_until(us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.read(SLOW, Size::Word), refused);
    assert_eq!(mcu.write(SLOW, Size::Word, 1), refused.map(|_| ()));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 26);
}

/// A flash controller. A write to the flash closes it, and 25 cycles later
/// the word is programmed, or erased if the write was of 0, and the flash
/// opens. An access to it before then is answered as it opens.
#[derive(Clone, Default)]
struct FlashRegs {
    written: Option<(u32, u32)>,
    waiting: bool,
}

impl MemoryMapped for FlashRegs {
    fn read(&mut self, _: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = true;
        Ok(0)
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.written = Some((addr, value));
        Ok(())
    }
}

impl Registers for FlashRegs {}

async fn program(cx: Cx<FlashRegs>) {
    loop {
        let Some((addr, value)) = cx.regs(|regs| regs.written.take()) else {
            cx.written().await;
            continue;
        };
        cx.access(|_, bus| bus.memory(MemoryRequest::Close(addr)));
        cx.clocks(25).await;
        cx.access(|_, bus| {
            bus.memory(match value {
                0 => MemoryRequest::Erase { addr, len: 4 },
                _ => MemoryRequest::Program { addr, data: value.to_le_bytes().to_vec() },
            });
            bus.memory(MemoryRequest::Open(addr));
        });
        if cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
            let access = cx.deferred().await;
            let read = cx.bus_read(access.addr, access.size).await;
            cx.answer(access, Ok(read.expect("the flash is open")));
        }
    }
}

/// A chip with [`FlashRegs`], and the program `elf` in its flash, which 0
/// shows too.
fn flash_chip(elf: &[u8]) -> Standalone {
    banked_flash_chip(elf, 1)
}

/// [`flash_chip`], with a flash of `banks` banks.
fn banked_flash_chip(elf: &[u8], banks: usize) -> Standalone {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let id = builder.unmapped("FLASH", Async::new(FlashRegs::default(), program));
    builder.programs_in_banks(id, "flash", banks);
    let mut mcu = Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// The write takes cycles 0 and 1, and the flash is closed for 25 cycles from
/// edge 2. The core has fetched nothing more, so it waits.
#[test]
fn the_core_waits_for_code_in_a_memory_that_is_being_programmed() {
    for flash in [FLASH, 0] {
        let mut mcu = flash_chip(thumb_asm!(
            "
                .word 0x20001000, main
                .thumb_func
            main:
                str r1, [r0]
                ldr r2, [r0]
                b .
            "
        ));
        (mcu.cpu.r[0], mcu.cpu.r[1]) = (flash + 0x800, 0x1234_5678);
        mcu.step().unwrap();
        assert_eq!(mcu.cycles(), 2);
        assert_eq!(mcu.read(0x800, Size::Word), Ok(0xFFFF_FFFF), "not programmed yet");
        assert_eq!(mcu.run_until(us(27)), Ok(Stop::Deadline));
        assert_eq!(mcu.cpu.r[2], 0);
        assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[2], 0x1234_5678);
        assert_eq!(mcu.read(FLASH + 0x800, Size::Word), Ok(0x1234_5678));
    }
}

#[test]
fn an_erased_word_of_flash_reads_as_all_ones() {
    let mut mcu = flash_chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0]
            str r2, [r0]
            ldr r3, [r0]
            b .
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2]) = (FLASH + 0x800, 0x1234_5678, 0);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[3], 0xFFFF_FFFF);
    assert_eq!(mcu.read(FLASH + 0x800, Size::Word), Ok(0xFFFF_FFFF));
}

/// Code in RAM runs on while the flash is programmed, until it reads the
/// flash.
#[test]
fn only_an_access_to_the_memory_that_is_being_programmed_waits() {
    let mut mcu = flash_chip(BX_R4);
    let code = [
        0x6001, // str r1, [r0]
        0x2307, // movs r3, #7
        0x6802, // ldr r2, [r0]
        0xE7FE, // b .
    ];
    for (addr, half) in (RAM..).step_by(2).zip(code) {
        mcu.write(addr, Size::Half, half).unwrap();
    }
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[4]) = (FLASH + 0x800, 0x1234_5678, RAM | 1);
    assert_eq!(mcu.run_until(us(15)), Ok(Stop::Deadline));
    assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0, 7));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[2], 0x1234_5678);
}

/// A flash with two banks closes the one that is being programmed, and the core
/// runs on from the other, at its alias too, until it reads the first.
#[test]
fn only_the_bank_that_is_being_programmed_closes() {
    for (code, target) in [(0, FLASH + 0x800), (FLASH, FLASH + 0x800), (FLASH, FLASH + 0xFFC)] {
        let mut mcu = banked_flash_chip(
            thumb_asm!(
                "
                    .word 0x20001000, main
                    .thumb_func
                main:
                    str r1, [r0]
                    ldr r3, [r5]
                    ldr r2, [r0]
                    b .
                "
            ),
            2,
        );
        mcu.cpu.pc = code + 8;
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[5]) = (target, 0x1234_5678, FLASH);
        assert_eq!(mcu.run_until(us(15)), Ok(Stop::Deadline));
        assert_eq!((mcu.cpu.r[2], mcu.cpu.r[3]), (0, 0x2000_1000));
        assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.r[2], 0x1234_5678);
    }
}

/// Jumps to the address in `r4`.
const BX_R4: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        bx r4
    "
);

/// Guards the flash from the chip's start. The word at the address that is
/// written to it, it reads as a bus master.
#[derive(Clone)]
struct GuardRegs {
    guard: Guard,
    read: Option<u32>,
    /// The last read of a bus master found nothing there.
    bus_error: bool,
}

/// Reads 1 if the last read of the bus master found nothing there.
impl MemoryMapped for GuardRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(u32::from(self.bus_error))
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        _: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        // The flash's writes come here too.
        if addr == LED {
            self.read = Some(value);
        }
        Ok(())
    }
}

impl Registers for GuardRegs {}

async fn guarding(cx: Cx<GuardRegs>) {
    cx.access(|regs, bus| {
        let guard = Some(regs.guard.clone());
        bus.memory(MemoryRequest::Guard { addr: FLASH, guard });
    });
    loop {
        cx.written().await;
        if let Some(addr) = cx.regs(|regs| regs.read.take()) {
            let answer = cx.bus_read(addr, Size::Word).await;
            cx.regs(|regs| regs.bus_error = answer.is_err());
        }
    }
}

const GUARDED: &str = "an access that the guard stops";

/// Has code at `code` read the word at `addr` of a flash with a guard, and
/// then write to it if `writes`, or has a bus master read it for `None`.
/// Whether that went through.
fn reach(guard: (Option<(u32, u32)>, bool), code: Option<u32>, addr: u32, writes: bool) -> bool {
    let (private, own_code) = guard;
    reach_with(
        Guard { private, own_code, read_only: Vec::new(), what: GUARDED },
        code,
        addr,
        writes,
    )
}

/// As [`reach`], with the guard `guard`.
fn reach_with(guard: Guard, code: Option<u32>, addr: u32, writes: bool) -> bool {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let regs = GuardRegs { guard, read: None, bus_error: false };
    let id = builder.peripheral("GUARD", LED, LED + 3, Async::new(regs, guarding));
    builder.programs(id, "flash");
    let mut mcu = Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(BX_R4, EM_ARM).unwrap()).unwrap();
    // LDR R2, [R0] or STR R1, [R0], and B . after it.
    let load = if writes { 0x6001_u16 } else { 0x6802 };
    let data: Vec<u8> = [load, 0xE7FE].iter().flat_map(|half| half.to_le_bytes()).collect();
    let start = code.unwrap_or(RAM);
    // The core runs code at 0 from the flash.
    let place = if start < 0x1000 { FLASH + start } else { start };
    mcu.load(&[Segment { addr: place, data }]).unwrap();
    (mcu.cpu.r[0], mcu.cpu.r[4]) = (addr, start | 1);
    if code.is_none() {
        mcu.cpu.r[0] = RAM + 0x100;
        mcu.write(LED, Size::Word, addr).unwrap();
    }
    match mcu.run(1_000) {
        Ok(_) => true,
        Err(fault) => {
            assert_eq!(fault, in_u1(ComponentFault::Unmodelled { what: GUARDED }));
            false
        }
    }
}

/// The area is 0x800 to 0xBFF of the flash, which 0 shows too.
#[test]
fn only_code_in_a_private_area_reaches_it() {
    let guard = (Some((FLASH + 0x800, FLASH + 0xBFF)), false);
    for writes in [false, true] {
        for base in [FLASH, 0] {
            let inside = Some(base + 0x900);
            assert!(reach(guard, inside, FLASH + 0x800, writes));
            assert!(reach(guard, inside, 0xBFC, writes));
            assert!(reach(guard, inside, FLASH + 0x400, writes));
            let outside = Some(base + 0x400);
            assert!(!reach(guard, outside, FLASH + 0x800, writes));
            assert!(!reach(guard, outside, 0xBFC, writes));
            assert!(reach(guard, outside, FLASH + 0x7FC, writes));
            assert!(reach(guard, outside, FLASH + 0xC00, writes));
        }
        assert!(!reach(guard, Some(RAM), FLASH + 0x800, writes));
        assert!(reach(guard, Some(RAM), FLASH + 0x7FC, writes));
    }
    assert!(!reach(guard, None, FLASH + 0x800, false));
    assert!(reach(guard, None, FLASH + 0x7FC, false));
}

#[test]
fn only_its_own_code_reaches_a_memory_whose_guard_says_so() {
    let guard = (None, true);
    for writes in [false, true] {
        assert!(reach(guard, Some(FLASH + 0x400), FLASH + 0x800, writes));
        assert!(!reach(guard, Some(RAM), FLASH + 0x800, writes));
        // The guard is the flash's alone.
        assert!(reach(guard, Some(RAM), RAM + 0x100, writes));
    }
    assert!(!reach(guard, None, FLASH + 0x800, false));
    assert!(reach(guard, None, RAM + 0x100, false));
}

/// An area that takes no writes is read by the core and the bus masters,
/// whatever code reads it, and a write to any of its bytes faults.
#[test]
fn nothing_writes_to_a_read_only_area() {
    let read_only = vec![(FLASH + 0x800, FLASH + 0x803), (FLASH + 0xC00, FLASH + 0xFFF)];
    let guard = Guard { private: None, own_code: false, read_only, what: GUARDED };
    let reaches = |code, addr, writes| reach_with(guard.clone(), code, addr, writes);
    for code in [Some(FLASH + 0x400), Some(RAM), Some(FLASH + 0x900)] {
        for addr in [FLASH + 0x800, 0xC00, FLASH + 0xFFC] {
            assert!(reaches(code, addr, false), "{code:x?} {addr:#x}");
            assert!(!reaches(code, addr, true), "{code:x?} {addr:#x}");
        }
        assert!(reaches(code, FLASH + 0x804, true));
        assert!(reaches(code, FLASH + 0xBFC, true));
    }
    assert!(reaches(None, FLASH + 0x800, false));
}

/// Forbids the RAM to run code when 1 is written to it, and allows it again
/// when 0 is.
#[derive(Clone)]
struct CodeRegs;

impl MemoryMapped for CodeRegs {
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
        let what = (value != 0).then_some(FORBIDDEN);
        cx.memory(MemoryRequest::ForbidCode { addr: RAM, what });
        Ok(())
    }
}

impl Registers for CodeRegs {}

const FORBIDDEN: &str = "code in the RAM";

#[test]
fn a_memory_that_is_forbidden_to_run_code_has_only_data() {
    // LDR R2, [R0] and STR R1, [R3], and B . after them.
    const PROGRAM: [u16; 3] = [0x6802, 0x6019, 0xE7FE];
    let run = |forbidden: &[u32], start: u32| {
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
        builder
            .memory("flash", FLASH, 0x1000, false, 0xFF)
            .alias(0, "flash")
            .memory("ram", RAM, 0x1000, true, 0);
        builder.peripheral("CODE", LED, LED + 3, Async::new(CodeRegs, async |_| ()));
        let mut mcu = Standalone::new(builder).unwrap();
        mcu.load(&elf_parse(BX_R4, EM_ARM).unwrap()).unwrap();
        let data: Vec<u8> = PROGRAM.iter().flat_map(|half| half.to_le_bytes()).collect();
        mcu.load(&[Segment { addr: start, data }]).unwrap();
        mcu.write(RAM + 0x100, Size::Word, 5).unwrap();
        for &value in forbidden {
            mcu.write(LED, Size::Word, value).unwrap();
        }
        (mcu.cpu.r[0], mcu.cpu.r[1]) = (RAM + 0x100, 7);
        (mcu.cpu.r[3], mcu.cpu.r[4]) = (RAM + 0x104, start | 1);
        let result = mcu.run(1_000).map(|_| ());
        result.map(|()| (mcu.cpu.r[2], mcu.read(RAM + 0x104, Size::Word).unwrap()))
    };
    let fault = Err(in_u1(ComponentFault::Undefined { what: FORBIDDEN }));
    assert_eq!(run(&[1], RAM), fault);
    assert_eq!(run(&[1], FLASH + 0x400), Ok((5, 7)));
    assert_eq!(run(&[], RAM), Ok((5, 7)));
    assert_eq!(run(&[1, 0], RAM), Ok((5, 7)));
}

/// RAM that only the core reaches holds what the core writes, and a bus
/// master that reads it finds nothing there, an access that faults.
#[test]
fn a_bus_master_finds_nothing_in_ram_that_only_the_core_reaches() {
    const CORE_RAM: u32 = 0x1000_0000;
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0)
        .core_ram("core", CORE_RAM, 0x400, 0);
    let guard = Guard { private: None, own_code: false, read_only: Vec::new(), what: GUARDED };
    let regs = GuardRegs { guard, read: None, bus_error: false };
    let id = builder.peripheral("GUARD", LED, LED + 3, Async::new(regs, guarding));
    builder.programs(id, "flash");
    let mut mcu = Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(BX_R4, EM_ARM).unwrap()).unwrap();
    // STR R1, [R0] and B . after it, from RAM.
    let data: Vec<u8> = [0x6001_u16, 0xE7FE].iter().flat_map(|half| half.to_le_bytes()).collect();
    mcu.load(&[Segment { addr: RAM, data }]).unwrap();
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[4]) = (CORE_RAM + 0x10, 0x1234_5678, RAM | 1);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.read(CORE_RAM + 0x10, Size::Word), Ok(0x1234_5678));
    mcu.write(LED, Size::Word, CORE_RAM + 0x10).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.read(LED, Size::Word), Ok(1));
    mcu.write(LED, Size::Word, RAM).unwrap();
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!(mcu.read(LED, Size::Word), Ok(0));
}

#[test]
fn the_core_runs_code_that_a_peripheral_holds() {
    let (mut mcu, led) = chip(BX_R4);
    (mcu.cpu.r[1], mcu.cpu.r[3], mcu.cpu.r[4]) = (1, LED, CODE | 1);
    assert_eq!(mcu.run_until(us(100)), Ok(Stop::Deadline));
    // Both halves of the BL were fetched: it links and goes on at 4.
    assert_eq!(mcu.cpu.lr, CODE + 5);
    assert_eq!(mcu.cpu.pc, CODE + 6);
    // BX takes 2 cycles and BL 3, per DDI 0484C table 3-1. The STR
    // starts at cycle 5, and its write takes effect at the end of its
    // second cycle.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(7), Level::High)));
}

#[test]
fn an_instruction_waits_for_a_fetch_that_is_answered_later() {
    let (mut mcu, led) = chip(BX_R4);
    (mcu.cpu.r[1], mcu.cpu.r[3], mcu.cpu.r[4]) = (1, LED, SLOW_CODE | 1);
    assert_eq!(mcu.run_until(us(200)), Ok(Stop::Deadline));
    assert_eq!(mcu.cpu.lr, SLOW_CODE + 5);
    // As from the code that answers at once, with 25 cycles more for
    // each halfword: two for the BL and one for the STR.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(7 + 3 * 25), Level::High)));
    // The loop at the end still waits for each of its fetches.
    assert_eq!(mcu.cpu.pc, SLOW_CODE + 6);
}

#[test]
fn code_that_a_peripheral_lets_the_core_read_ahead_runs_without_accesses() {
    let (mut mcu, led) = chip(BX_R4);
    (mcu.cpu.r[1], mcu.cpu.r[3], mcu.cpu.r[4]) = (1, LED, PEEKED_CODE | 1);
    // No fetch is an access to the peripheral, so the loop at the end
    // changes nothing, as in memory.
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.lr, PEEKED_CODE + 5);
    assert_eq!(mcu.cpu.pc, PEEKED_CODE + 6);
    // The timing is that of code which is read.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(7), Level::High)));
    // What the peripheral does not answer ahead is read.
    mcu.core_reset();
    mcu.cpu.r[4] = (PEEKED_CODE + 8) | 1;
    let after = PeripheralFault::Unmodelled { what: "code after the program" };
    assert_eq!(mcu.run(1_000), Err(in_u1(in_peripheral("PEEKED_CODE", after))));
}

#[test]
fn a_fetch_from_an_address_that_nothing_has_is_a_bad_program_address() {
    let (mut mcu, _) = chip(BX_R4);
    mcu.cpu.r[4] = 0x6000_0001;
    let fault = ComponentFault::BadProgramAddress { word_addr: 0x6000_0000 };
    assert_eq!(mcu.run(1_000), Err(in_u1(fault)));
}

#[test]
fn a_fault_of_the_peripheral_that_holds_the_code_names_it() {
    let (mut mcu, _) = chip(BX_R4);
    mcu.cpu.r[4] = (CODE + 8) | 1;
    let after = PeripheralFault::Unmodelled { what: "code after the program" };
    assert_eq!(mcu.run(1_000), Err(in_u1(in_peripheral("CODE", after))));
}

#[test]
fn a_peripheral_can_have_more_than_one_range_of_addresses() {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder.memory("flash", 0, 0x1000, false, 0xFF);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        let led = builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.claim(led, 0x5000_0000, 0x5000_0003);
        builder
    });
    let id = Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.write(0x5000_0000, Size::Word, 1).unwrap();
    assert_eq!(mcu.read(LED, Size::Word), Ok(1));
    assert_eq!(mcu.read(0x5000_0000, Size::Word), Ok(1));
    let fault = ComponentFault::BadDataAddress { addr: 0x5000_0004 };
    assert_eq!(mcu.read(0x5000_0004, Size::Word), Err(in_u1(fault)));
}

#[test]
fn a_loop_that_changes_nothing_ends_the_run() {
    let (mut mcu, _) = chip(B_SELF);
    assert_eq!(mcu.run(1_000_000), Ok(Stop::Halted));
}

/// SysTick every 1000 cycles toggles the LED from its handler, while the
/// core sleeps in WFI. The simulation has to wake the sleeping chip for
/// SysTick.
#[test]
fn systick_wakes_a_sleeping_chip() {
    let (mut mcu, led) = chip(SYSTICK_TOGGLES_THE_LED);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) =
        (0xE000_E010, 0b111, 0xE000_E014, 999);
    mcu.cpu.r[4] = LED;
    assert_eq!(mcu.run(10_500), Ok(Stop::Deadline));
    // SysTick reaches zero at 1003, 2003, ...: entry takes 15 cycles, and
    // the STR in the handler ends 4 cycles later.
    let toggles: Vec<Time> =
        mcu.nets().history(led).iter().map(|&(time, _)| time).filter(|&t| t > Time::ZERO).collect();
    let expected: Vec<Time> = (0..10).map(|k| us(1022 + 1000 * k)).collect();
    assert_eq!(toggles, expected);
}

/// Loading firmware again resets the core, but the chip's time goes on:
/// the simulation around it cannot go back. SysTick counts from the reset.
#[test]
fn reloading_firmware_keeps_the_time() {
    let (mut mcu, led) = chip(SYSTICK_TOGGLES_THE_LED);
    let start = |mcu: &mut Standalone| {
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3], mcu.cpu.r[4]) =
            (0xE000_E010, 0b111, 0xE000_E014, 999, LED);
    };
    start(&mut mcu);
    assert_eq!(mcu.run(2_500), Ok(Stop::Deadline));
    let reloaded = mcu.cycles();
    assert!(reloaded >= 2_500);

    let image = mcu.mem.region("flash").unwrap().to_vec();
    mcu.load(&[Segment { addr: FLASH, data: image }]).unwrap();
    let main = label(SYSTICK_TOGGLES_THE_LED, "main");
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (main, reloaded));
    start(&mut mcu);
    assert_eq!(mcu.run(2_500), Ok(Stop::Deadline));
    // As in `systick_wakes_a_sleeping_chip`, counting from the reload.
    let toggles: Vec<Time> = mcu.nets().history(led).iter().map(|&(time, _)| time).collect();
    let expected = [1022, 2022, reloaded + 1022, reloaded + 2022].map(us);
    assert_eq!(toggles[1..], expected);
}

/// A peripheral's interrupt reaches a core spinning in `B .`: the chip is
/// blocked, and the simulation wakes it when the request appears.
#[test]
fn a_peripheral_interrupt_reaches_a_spinning_core() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 16 // IRQ 0
            .word handler
            .org 0x100
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            b .
            .thumb_func
        handler:
            str r6, [r0] // clear the request
            movs r7, #1
            bx lr
        "
    );
    let (mut mcu, _) = chip(elf);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    while mcu.cpu.ipsr == 0 {
        mcu.step().unwrap();
    }
    // The timer starts at edge 4 and raises its flag at 104; the request
    // shows from 105, and B . ends at even cycles, so entry starts at 106.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (label(elf, "handler"), 106 + 15));
    while mcu.cpu.ipsr != 0 {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cpu.r[7], 1);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted), "nothing more happens");
}

/// A core skipping round `B .` skips whole iterations: with the loop on odd
/// cycles, the wake at the timer's even cycle must not put it mid-loop.
#[test]
fn a_spinning_core_skips_whole_iterations() {
    // NOP is the hint, not the MOV that gas makes of `nop` for ARMv6-M.
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 16 // IRQ 0
            .word handler
            .org 0x100
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            .inst.n 0xbf00 // NOP
            b .
            .thumb_func
        handler:
            str r6, [r0]
            bx lr
        "
    );
    let (mut mcu, _) = chip(elf);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    while mcu.cpu.ipsr == 0 {
        mcu.step().unwrap();
    }
    // The flag goes up at 104 and shows from 105, where an iteration of
    // B . (started at 5) ends, so entry starts there.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (label(elf, "handler"), 105 + 15));
}

/// A core asleep in WFI wakes for a peripheral's request: nothing else is
/// due, so the chip itself has to wake the simulation when the request
/// appears, one cycle after the flag.
#[test]
fn a_peripheral_interrupt_wakes_a_sleeping_core() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .org 4 * 16 // IRQ 0
            .word handler
            .org 0x100
            .thumb_func
        main:
            str r3, [r2]
            str r1, [r0]
            wfi
            b .
            .thumb_func
        handler:
            str r6, [r0]
            bx lr
        "
    );
    let (mut mcu, _) = chip(elf);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (TIMER, 1, 0xE000_E100, 1);
    mcu.cpu.r[6] = 0;
    for _ in 0..100 {
        if mcu.cpu.ipsr != 0 {
            break;
        }
        mcu.step().unwrap();
    }
    // The flag goes up at 104 and the request shows from 105.
    assert_eq!((mcu.cpu.pc, mcu.cycles()), (label(elf, "handler"), 105 + 15));
}

/// A debugger's access happens at the core's cycle, after everything due
/// by then, also when the core has run past where the simulation stopped.
#[test]
fn a_debug_access_sees_what_is_due_at_the_cores_cycle() {
    let (mut mcu, _) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0] // start the timer at edge 2
        again:
            .inst.n 0xbf00 // NOP
            .inst.n 0xbf00
            b again
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (TIMER, 1);
    assert_eq!(mcu.run_until(Time::from_us(101)), Ok(Stop::Deadline));
    assert_eq!(mcu.cycles(), 102, "the branch from 100 ends past the deadline");
    assert_eq!(mcu.read(TIMER, Size::Word), Ok(1), "the flag went up at 102");
}

/// A write that switches the clock does so at the edge it takes effect:
/// the cycles before keep their times, the ones after are at the new
/// frequency. A peripheral counting cycles across the switch counts the
/// same number of them.
#[test]
fn a_register_write_can_switch_the_chip_clock() {
    let (mut mcu, led) = chip(thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r3, [r2] // start the timer at edge 2
            str r1, [r0] // switch to 4 MHz at edge 4
            str r5, [r4] // LED on at edge 6
            b .
        "
    ));
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (CLOCK, 4_000_000, TIMER, 1);
    (mcu.cpu.r[4], mcu.cpu.r[5]) = (LED, 1);
    for _ in 0..3 {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.chip.clock().hz(), 4_000_000);
    assert_eq!(mcu.time_of_cycle(4), us(4), "edges up to the switch keep their times");
    assert_eq!(mcu.nets().history(led).last(), Some(&(Time::from_ns(4_500), Level::High)));
    // The timer's flag goes up 100 cycles after edge 2: at edge 102, which
    // is 4 µs + 98 quarter microseconds.
    // B . goes round in two cycles from edge 6, so the core stops on even
    // edges.
    assert_eq!(mcu.advance_to(Time::from_ns(27_750)), Ok(Stop::Deadline));
    assert_eq!((mcu.cycles(), mcu.read(TIMER, Size::Word)), (100, Ok(0)));
    assert_eq!(mcu.advance_to(Time::from_ns(28_500)), Ok(Stop::Deadline));
    assert_eq!((mcu.cycles(), mcu.read(TIMER, Size::Word)), (102, Ok(1)));
}

#[test]
fn a_write_to_a_rom_has_no_effect_and_one_to_flash_is_not_modelled() {
    let mut builder = Builder::new("SAMPLE", Config::cortex_m0plus(), 1_000_000);
    let mut contents = vec![0; 0x100];
    contents[..4].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
    builder.rom("rom", 0, contents).memory("flash", FLASH, 0x100, false, 0xFF);
    let mut mcu = Standalone::new(builder).unwrap();
    assert_eq!(mcu.write(0, Size::Word, 0xFFFF_FFFF), Ok(()));
    assert_eq!(mcu.read(0, Size::Word), Ok(0x4433_2211));
    let component = Component { reference: "U1".into(), value: Some("SAMPLE".into()) };
    let fault = ComponentFault::Unmodelled { what: "writing to flash" };
    let result = mcu.write(FLASH, Size::Word, 0);
    assert_eq!(result, Err(Fault::Component { component, fault }));
    let message = "U1 (SAMPLE): writing to flash is not modelled yet";
    assert_eq!(result.unwrap_err().to_string(), message);
}

/// Without memory at address 0 the core has no vector table to reset
/// from: that is a mistake in the chip's description, found when it is
/// built rather than when firmware is loaded.
#[test]
fn a_chip_without_memory_at_address_0_is_refused() {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF);
    let Err(error) = Standalone::new(builder) else { panic!("the chip was built") };
    assert_eq!(
        error.to_string(),
        "cannot build the TEST: a Cortex-M core needs memory at 0x00000000 for its vector table"
    );
}

/// A pad is found by its name, and a name the chip has no pad for is an
/// error that lists the pads it has.
#[test]
fn an_unknown_pad_is_named_with_the_pads_there_are() {
    let (mcu, net) = chip(B_SELF);
    assert_eq!(mcu.pad("LED"), Ok(net));
    let error = mcu.pad("LDE").unwrap_err();
    assert_eq!(error.to_string(), "the TEST has no pad LDE. Its pads are LED");
}

// ---- chips that share a net ----

/// An open-drain output: writing 1 pulls its net low, writing 0 lets it
/// go.
struct OpenDrain(DriverId);

impl MemoryMapped for OpenDrain {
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
        cx.drive(self.0, if value & 1 != 0 { Drive::Low } else { Drive::HighZ });
        Ok(())
    }
}

impl Peripheral for OpenDrain {
    fn poll(&mut self, _: &mut BusCx) {}
}

/// Two chips on different clocks change one net in the order of their
/// writes, not in the order the simulation executes their instructions.
/// The slow chip's first store ends after the fast chip has pulled the
/// net low and let it go again. A store takes two cycles (Cortex-M0+ TRM,
/// DDI 0484C, table 3-1), and takes effect at the edge that ends it.
#[test]
fn chips_on_different_clocks_change_a_shared_net_in_time_order() {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let wire = sim.net_add("wire");
    let bench = sim.component_add("bench", None);
    sim.rails_set(bench, rails);
    let pull_up = sim.build(bench).driver_add(wire, Electrical::PLACEHOLDER);
    sim.drive(pull_up, Drive::PullUp);

    let low = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0] // low from 2 us
            b .
        "
    );
    let pulse = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r1, [r0] // low from 125 ns
            str r3, [r2] // let go at 250 ns
            b .
        "
    );
    for (index, (hz, elf)) in [(1_000_000, low), (16_000_000, pulse)].into_iter().enumerate() {
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), hz);
        builder
            .memory("flash", FLASH, 0x1000, false, 0xFF)
            .alias(0, "flash")
            .memory("ram", RAM, 0x1000, true, 0);
        let described = Described(move |sim: &mut sim::Builder| {
            builder.peripheral(
                "PAD",
                LED,
                LED + 3,
                OpenDrain(sim.driver_add(wire, Electrical::PLACEHOLDER)),
            );
            builder
        });
        let id = Mcu::builder(format!("U{}", index + 1), described)
            .rails(rails)
            .build(&mut sim)
            .unwrap();
        let mcu = sim.get_mut(id);
        mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
        (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (LED, 1, LED, 0);
    }

    assert_eq!(sim.run_until(us(10)), Ok(Stop::Halted));
    assert_eq!(
        sim.nets().history(wire),
        [
            (Time::ZERO, Level::High),
            (Time::from_ns(125), Level::Low),
            (Time::from_ns(250), Level::High),
            (us(2), Level::Low),
        ]
    );
}

/// A reset of the chip, at the cycle the core has reached, resets the core
/// and every peripheral: the clock runs at its power-on frequency again,
/// what the peripherals share is as it was built, the LED's pin is let go,
/// and the timer forgets the count it had started. Time goes on.
#[test]
fn a_reset_resets_the_core_and_every_peripheral() {
    const PROGRAM: &[u8] = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            str r3, [r2] // start the timer at edge 2
            str r1, [r0] // switch to 4 MHz at edge 4
            str r5, [r4] // LED on at edge 6
            b .
        "
    );
    let (mut mcu, led) = chip(PROGRAM);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[2], mcu.cpu.r[3]) = (CLOCK, 4_000_000, TIMER, 1);
    (mcu.cpu.r[4], mcu.cpu.r[5]) = (LED, 1);
    for _ in 0..4 {
        mcu.step().unwrap();
    }
    assert_eq!((mcu.chip.clock().hz(), *mcu.chip.shared::<u32>()), (4_000_000, 1));
    assert_eq!(mcu.nets().level(led), Level::High);

    let cycle = mcu.cycles();
    assert_eq!(mcu.reset(Reset::External), Ok(()));
    assert_eq!((mcu.cycles(), mcu.cpu.pc), (cycle, label(PROGRAM, "main")));
    assert_eq!((mcu.chip.clock().hz(), *mcu.chip.shared::<u32>()), (1_000_000, 0));
    assert_eq!(mcu.nets().level(led), Level::Floating);

    // Nothing is left to happen: the timer's flag does not go up.
    mcu.load(&elf_parse(B_SELF, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.read(TIMER, Size::Word), Ok(0));
}

/// A reset pin, as on most chips: the chip is held in reset while its net
/// is low.
#[derive(Clone)]
struct ResetPin {
    net: NetId,
}

impl MemoryMapped for ResetPin {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a register of the reset pin" })
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a register of the reset pin" })
    }
}

impl Registers for ResetPin {}

async fn hold_while_low(cx: Cx<ResetPin>) {
    let net = cx.regs(|pin| pin.net);
    loop {
        let changed = cx.changed(net);
        if cx.level(net) == Level::Low {
            cx.access(|_, bus| bus.hold_in_reset(Reset::External));
        } else {
            cx.access(|_, bus| bus.reset_release());
        }
        changed.await;
    }
}

const RESET: u32 = 0x4000_3000;

/// Turns the LED on and spins.
const LED_ON: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        ldr r4, =0x40000000
        movs r5, #1
        str r5, [r4]
        b .
    "
);

/// The chip of [`chip`] running [`LED_ON`], with a reset pin whose net a
/// test drives high, and other peripherals the test adds. Returns it, the
/// LED's net and the driver of the reset pin's net.
fn chip_with_reset_pin(
    add: impl FnOnce(&mut Builder, &mut sim::Builder) + Send + 'static,
) -> (Standalone, NetId, DriverId) {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let led = sim.net_add("LED");
    let nrst = sim.net_add("NRST");
    let mut bench = sim.component_build("bench", None).on(rails);
    let board = bench.driver_add(nrst, Electrical::PLACEHOLDER);
    bench.drive(board, Drive::High);
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(led, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral(
            "RESET",
            RESET,
            RESET + 3,
            Async::new(ResetPin { net: nrst }, hold_while_low),
        );
        add(&mut builder, sim);
        builder
    });
    let id = Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(LED_ON, EM_ARM).unwrap()).unwrap();
    (mcu, led, board)
}

/// A peripheral that holds its chip in reset resets it at once: the LED's
/// pin is let go. The core does not run while the chip is held, and starts
/// from its reset vector when it is let go. The reset pin, reset with the
/// chip, holds it again, which does not reset it again.
#[test]
fn a_chip_held_in_reset_runs_once_it_is_let_go() {
    let (mut mcu, led, nrst) = chip_with_reset_pin(|_, _| {});
    assert_eq!(mcu.advance_to(us(20)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().level(led), Level::High);

    mcu.driver_schedule(nrst, Drive::Low, us(30));
    assert_eq!(mcu.advance_to(us(50)), Ok(Stop::Deadline));
    assert!(mcu.chip.held_in_reset());
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(30), Level::Floating)));
    assert_eq!(mcu.cpu.pc, label(LED_ON, "main"));

    mcu.driver_schedule(nrst, Drive::High, us(60));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert!(!mcu.chip.held_in_reset());
    let history = mcu.nets().history(led);
    assert!(matches!(history.last(), Some(&(at, Level::High)) if at > us(60)), "{history:?}");
}

/// A chip runs from power-on, and after a reset from the cycle it was let
/// go, or from the reset's if nothing held it. It does not run while held.
#[test]
fn a_chip_runs_from_the_cycle_it_was_let_go() {
    let (mut mcu, _, nrst) = chip_with_reset_pin(|_, _| {});
    assert_eq!(mcu.chip.running_since(), Some(0));

    mcu.driver_schedule(nrst, Drive::Low, us(30));
    assert_eq!(mcu.advance_to(us(50)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.running_since(), None);

    mcu.driver_schedule(nrst, Drive::High, us(60));
    assert_eq!(mcu.advance_to(us(100)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.running_since(), Some(60));

    let cycle = mcu.cycles();
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(mcu.chip.running_since(), Some(cycle));
}

/// Holds the chip in the reset that a write selects, or has a memory lose its
/// supply. Logs the causes of the chip's resets.
struct Regulator {
    resets: Arc<Mutex<Vec<Reset>>>,
}

/// What a write to [`Regulator`] does.
const STANDBY: u32 = 0;
const HOLD: u32 = 1;
const RAM_OFF: u32 = 2;
const FLASH_OFF: u32 = 3;
const REFUSED: u32 = 4;
const SHUTDOWN: u32 = 5;
const PART_OFF: u32 = 6;
const PART_OUTSIDE: u32 = 7;

impl MemoryMapped for Regulator {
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
        match value {
            STANDBY => cx.hold_in_reset(Reset::Standby),
            SHUTDOWN => cx.hold_in_reset(Reset::Shutdown),
            HOLD => cx.hold_in_reset(Reset::External),
            REFUSED => {
                cx.hold_in_reset(Reset::Standby);
                return Err(PeripheralFault::Unmodelled { what: "this Standby" });
            }
            RAM_OFF => cx.memory(MemoryRequest::PowerOff(RAM)),
            PART_OFF => cx.memory(MemoryRequest::PowerOffPart { addr: RAM + 0x100, len: 0x80 }),
            PART_OUTSIDE => {
                cx.memory(MemoryRequest::PowerOffPart { addr: RAM + 0xF00, len: 0x200 });
            }
            _ => cx.memory(MemoryRequest::PowerOff(FLASH)),
        }
        Ok(())
    }
}

impl Peripheral for Regulator {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, cause: Reset, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.resets.lock().unwrap().push(cause);
        Ok(())
    }
}

/// A chip running [`LED_ON`] with a [`Regulator`] at [`CLOCK`], and the causes
/// of its resets.
fn chip_with_regulator() -> (Standalone, Arc<Mutex<Vec<Reset>>>) {
    let resets = Arc::new(Mutex::new(Vec::new()));
    let log = resets.clone();
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0)
        .peripheral("REGULATOR", CLOCK, CLOCK + 3, Regulator { resets: log });
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let id = Mcu::builder("U1", Described(move |_: &mut sim::Builder| builder))
        .rails(rails)
        .build(&mut sim)
        .unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(LED_ON, EM_ARM).unwrap()).unwrap();
    resets.lock().unwrap().clear();
    (mcu, resets)
}

/// A part of a memory whose supply goes off loses what it holds, and the rest
/// does not. A part that reaches beyond the memory is a fault.
#[test]
fn a_part_of_a_memory_can_lose_its_supply() {
    let (mut mcu, _) = chip_with_regulator();
    let words = [RAM + 0xFC, RAM + 0x100, RAM + 0x17C, RAM + 0x180];
    for addr in words {
        mcu.write(addr, Size::Word, 0x600D).unwrap();
    }
    mcu.write(CLOCK, Size::Word, PART_OFF).unwrap();
    let left = words.map(|addr| mcu.mem.peek(addr, Size::Word).unwrap());
    assert_eq!(left, [0x600D, 0, 0, 0x600D]);
    let outside = mcu.write(CLOCK, Size::Word, PART_OUTSIDE).and_then(|()| mcu.run(1).map(drop));
    assert!(outside.is_err());
}

/// A chip in Standby or Shutdown is reset again by another cause, and stays
/// held. A chip that is held in any reset is not reset again by either, nor
/// twice by the same cause.
#[test]
fn another_reset_ends_standby_and_shutdown() {
    for (mode, cause) in [(STANDBY, Reset::Standby), (SHUTDOWN, Reset::Shutdown)] {
        let (mut mcu, resets) = chip_with_regulator();
        for value in [mode, STANDBY, SHUTDOWN, HOLD, HOLD, mode] {
            mcu.write(CLOCK, Size::Word, value).unwrap();
            assert!(mcu.chip.held_in_reset());
        }
        assert_eq!(*resets.lock().unwrap(), [cause, Reset::External]);
    }
}

/// Stores r1 at r0, and spins.
const STORE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        str r1, [r0]
        b .
    "
);

/// A fault stops the run even if the request that raised it reset the chip too.
#[test]
fn a_reset_does_not_hide_a_fault() {
    let (mut mcu, resets) = chip_with_regulator();
    mcu.load(&elf_parse(STORE, EM_ARM).unwrap()).unwrap();
    resets.lock().unwrap().clear();
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (CLOCK, REFUSED);
    let fault = PeripheralFault::Unmodelled { what: "this Standby" };
    assert_eq!(mcu.advance_to(us(10)), Err(in_u1(in_peripheral("REGULATOR", fault))));
    assert_eq!(*resets.lock().unwrap(), [Reset::Standby]);
}

/// Resets the chip in cycle 1, until cycle `N` if that is not 0.
async fn reset_in_cycle_1<const N: u64>(cx: Cx<ResetLogic>) {
    if let Some((Reset::External, _)) = cx.last_reset() {
        if N != 0 {
            if N > 1 {
                cx.until(N).await;
            }
            cx.access(|_, bus| bus.reset_release());
        }
    } else {
        cx.until(1).await;
        cx.access(|_, bus| bus.hold_in_reset(Reset::External));
    }
    std::future::pending::<()>().await;
}

/// A chip that runs [`STORE`], which stores in cycle 1.
fn storing(address: u32, reset: Option<Async<ResetLogic>>) -> Standalone {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0)
        .peripheral("CLOCK", CLOCK, CLOCK + 3, ClockControl);
    builder.shared(0u32);
    if let Some(reset) = reset {
        builder.unmapped("RESET", reset);
    }
    let mut mcu = Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(STORE, EM_ARM).unwrap()).unwrap();
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (address, 2_000_000);
    mcu
}

/// A reset in the cycle in which the core accesses a register ends the
/// instruction. The access does not happen, and one that is a bus error
/// raises no HardFault.
#[test]
fn a_reset_ends_an_instruction_before_its_access() {
    const NOTHING: u32 = 0x6000_0000;
    let mut mcu = storing(CLOCK, None);
    assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
    assert_eq!(mcu.chip.clock().hz(), 2_000_000);
    assert!(storing(NOTHING, None).advance_to(us(10)).is_err());

    for address in [CLOCK, NOTHING] {
        let mut mcu = storing(address, Some(Async::new(ResetLogic, reset_in_cycle_1::<0>)));
        assert_eq!(mcu.advance_to(us(10)), Ok(Stop::Deadline));
        assert!(mcu.chip.held_in_reset());
        assert_eq!(mcu.chip.clock().hz(), 1_000_000);
    }
}

/// The core starts again after such a reset, when the chip is let go.
#[test]
fn the_core_starts_again_after_a_reset_during_an_access() {
    let reset = Async::new(ResetLogic, reset_in_cycle_1::<5>);
    let mut mcu = storing(CLOCK, Some(reset));
    mcu.advance_to(us(4)).unwrap();
    assert!(mcu.chip.held_in_reset());
    (mcu.cpu.r[0], mcu.cpu.r[1]) = (CLOCK, 2_000_000);
    mcu.advance_to(us(5)).unwrap();
    assert_eq!((mcu.cycles(), mcu.cpu.pc), (5, label(STORE, "main")));
    mcu.advance_to(us(20)).unwrap();
    assert_eq!(mcu.chip.clock().hz(), 2_000_000, "it stored this time");
}

/// A chip that is let go in the cycle of its reset starts again after that
/// cycle, not at the time at which the instruction began.
#[test]
fn the_core_does_not_start_again_before_a_reset_during_an_access() {
    let reset = Async::new(ResetLogic, reset_in_cycle_1::<1>);
    let mut mcu = storing(CLOCK, Some(reset));
    // The reset clears r0, so the core stores at address 0, in flash.
    assert!(mcu.advance_to(us(10)).is_err());
    assert_eq!(mcu.cycles(), 2);
}

/// A memory whose supply goes off holds what it held at power-on. Flash
/// memory does not lose what it holds, so asking for that is a mistake.
#[test]
fn a_memory_loses_what_it_holds_with_its_supply() {
    let (mut mcu, _) = chip_with_regulator();
    for address in [RAM, RAM + 0xFFC] {
        mcu.write(address, Size::Word, 0x1234_5678).unwrap();
    }
    mcu.write(CLOCK, Size::Word, RAM_OFF).unwrap();
    for address in [RAM, RAM + 0xFFC] {
        assert_eq!(mcu.read(address, Size::Word), Ok(0));
    }
    mcu.write(CLOCK, Size::Word, FLASH_OFF).unwrap();
    let fault = ComponentFault::BadDataAddress { addr: FLASH };
    assert_eq!(mcu.advance_to(us(1)), Err(in_u1(fault)));
}

/// A reset that a peripheral asks for fails, as any reset does, if another
/// peripheral cannot reset. The run stops with the fault.
#[test]
fn a_reset_from_a_peripheral_stops_the_run_if_another_cannot_reset() {
    let (mut mcu, _, nrst) = chip_with_reset_pin(|builder, sim| {
        let net = sim.net_add("SDA");
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("I2C", CLOCK, CLOCK + 3, OpenDrain(driver));
    });
    mcu.driver_schedule(nrst, Drive::Low, us(30));
    assert_eq!(
        mcu.advance_to(us(50)),
        Err(in_u1(in_peripheral("I2C", PeripheralFault::Unmodelled { what: "its reset" })))
    );
}

/// Copies the word in r1 to the address in r5 through the copier: it
/// stores the word at the start of RAM, has the copier copy it from
/// there, then sleeps.
const COPIES_A_WORD: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        str r1, [r0] // RAM
        str r0, [r4] // copy from RAM
        str r5, [r4, #4] // to r5, at edge 6
    sleep:
        wfi
        b sleep
    "
);

/// A peripheral that is a bus master reads what the core stored in memory,
/// and writes to another peripheral's register, at the cycles it asks.
#[test]
fn a_bus_master_reaches_memory_and_the_other_peripherals() {
    let (mut mcu, led) = chip(COPIES_A_WORD);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[4], mcu.cpu.r[5]) = (RAM, 1, COPY, LED);
    assert_eq!(mcu.advance_to(us(30)), Ok(Stop::Deadline));
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(16), Level::High)));
}

/// A fault in a bus master's access, made while the core sleeps, stops
/// the run.
#[test]
fn a_fault_in_a_bus_masters_access_stops_the_run() {
    let (mut mcu, _) = chip(COPIES_A_WORD);
    (mcu.cpu.r[0], mcu.cpu.r[1], mcu.cpu.r[4], mcu.cpu.r[5]) = (RAM, 1, COPY, CLOCK);
    let what = "a bus master's write that changes the clock";
    assert_eq!(mcu.advance_to(us(30)), Err(in_u1(ComponentFault::Unmodelled { what })));
}

/// A chip with an ARMv7-M core, with the LED, the timer and the slow
/// register of [`chip`], and [`ResetLogic`] if `reset_logic`.
fn m4_chip(elf: &[u8], reset_logic: bool) -> (v7m::Standalone, NetId) {
    let mut builder = Builder::new("TEST", v7m::Config::cortex_m4f(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
        builder.peripheral("SLOW", SLOW, SLOW + 3, Async::new(SlowRegs, answer_slowly));
        if reset_logic {
            builder.unmapped("RESET", Async::new(ResetLogic, release_after_10_cycles));
        }
        builder.pad("LED", net);
        builder
    });
    let id = v7m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v7m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let net = mcu.pad("LED").unwrap();
    (mcu, net)
}

/// A chip with an ARMv7-M core runs its 32-bit instructions, and one of
/// them waits for a peripheral as an ARMv6-M core's would.
#[test]
fn an_armv7m_core_in_a_chip_waits_for_a_peripheral_that_answers_later() {
    let (mut mcu, led) = m4_chip(
        thumb_asm!(
            "
                .syntax unified
                .cpu cortex-m4
                .word 0x20001000, main
                .thumb_func
            main:
                movw r0, #0x3000
                movt r0, #0x4000
                ldr.w r2, [r0]
                movw r3, #0
                movt r3, #0x4000
                movs r1, #1
                str.w r1, [r3]
                b .
            "
        ),
        false,
    );
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert!(mcu.cpu.reg(2) >= 25, "the read waited for the answer: {}", mcu.cpu.reg(2));
    let (at, level) = *mcu.nets().history(led).last().unwrap();
    assert_eq!(level, Level::High);
    assert!(at > us(u64::from(mcu.cpu.reg(2))), "the store came after the answer");
}

/// The lazy save of the floating-point state keeps the PC, the SP and IPSR,
/// but it is no branch to itself: the instruction that set it off runs once
/// it is done, and the program carries on.
///
/// DDI 0403E.e B1.6.3, ExecuteFPCheck() and PreserveFPState().
#[test]
fn an_armv7m_core_in_a_chip_runs_on_after_a_lazy_save() {
    let (mut mcu, _) = m4_chip(
        thumb_asm!(
            "
                .syntax unified
                .cpu cortex-m4
                .fpu fpv4-sp-d16
                .word 0x20001000, main
                .org 4 * 11
                .word svc
                .org 0x100
                .thumb_func
            main:
                ldr r0, =0xE000ED88
                mov r1, #0xF00000
                str r1, [r0]
                dsb
                isb
                vmov s0, r0
                svc #0
                movs r3, #1
                b .
                .thumb_func
            svc:
                vmov s0, r1
                movs r4, #1
                bx lr
            "
        ),
        false,
    );
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.reg(4), mcu.cpu.reg(3), mcu.cpu.s[0]), (1, 1, 0xE000_ED88));
}

/// A peripheral's interrupt reaches a chip's ARMv7-M core, which runs
/// its handler and returns.
#[test]
fn a_peripheral_interrupt_reaches_an_armv7m_core() {
    let elf = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .org 4 * 16 // IRQ 0
            .word handler
            .org 0x100
            .thumb_func
        main:
            movw r0, #0x1000
            movt r0, #0x4000
            movw r2, #0xE100
            movt r2, #0xE000
            movs r1, #1
            str r1, [r2] // enable IRQ 0
            str r1, [r0] // start the timer
            b .
            .thumb_func
        handler:
            movs r6, #0
            str r6, [r0] // clear the request
            movs r7, #1
            bx lr
        "
    );
    let (mut mcu, _) = m4_chip(elf, false);
    while mcu.cpu.ipsr == 0 {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cpu.pc, label(elf, "handler"));
    assert!(mcu.cycles() > 100, "the timer counted first");
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.ipsr, mcu.cpu.reg(7)), (0, 1));
}

/// A peripheral whose lines start past IRQ63 reaches a chip's ARMv7-M core
/// with 85 lines, as the STM32F303xE's SPI4 does on IRQ84 (RM0316 rev 10 table
/// 82): the core enters exception 100.
#[test]
fn a_peripheral_interrupt_past_irq63_reaches_an_armv7m_core() {
    let elf = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .org 4 * 100 // IRQ 84
            .word handler
            .org 0x200
            .thumb_func
        main:
            movw r0, #0x1000
            movt r0, #0x4000
            movw r2, #0xE108
            movt r2, #0xE000
            movs r1, #1
            lsls r3, r1, #20
            str r3, [r2] // enable IRQ 84 in NVIC_ISER2
            str r1, [r0] // start the timer
            b .
            .thumb_func
        handler:
            movs r6, #0
            str r6, [r0] // clear the request
            movs r7, #1
            bx lr
        "
    );
    let config = v7m::Config { irq_count: 85, ..v7m::Config::cortex_m4f() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let described = Described(move |_: &mut sim::Builder| {
        let timer =
            builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
        // The timer requests its bit 0, which is then the chip's line 84.
        builder.lines_place(timer, 84);
        builder
    });
    let id = v7m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v7m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    for _ in 0..10_000 {
        if mcu.cpu.ipsr != 0 {
            break;
        }
        mcu.step().unwrap();
    }
    assert_eq!((mcu.cpu.ipsr, mcu.cpu.pc), (100, label(elf, "handler")));
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.ipsr, mcu.cpu.reg(7)), (0, 1));
}

/// A peripheral's interrupt wakes a chip's ARMv7-M core from WFI.
#[test]
fn a_peripheral_interrupt_wakes_a_sleeping_armv7m_core() {
    let elf = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .org 4 * 16 // IRQ 0
            .word handler
            .org 0x100
            .thumb_func
        main:
            movw r0, #0x1000
            movt r0, #0x4000
            movw r2, #0xE100
            movt r2, #0xE000
            movs r1, #1
            str r1, [r2] // enable IRQ 0
            str r1, [r0] // start the timer
        sleep:
            wfi
            b sleep
            .thumb_func
        handler:
            movs r6, #0
            str r6, [r0] // clear the request
            adds r7, #1
            bx lr
        "
    );
    let (mut mcu, _) = m4_chip(elf, false);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert!(mcu.cpu.sleeping());
    assert_eq!(mcu.cpu.reg(7), 1, "the handler ran once");
}

/// A store that pipelines after a load takes no cycle of its own, and
/// neither does an IT that folds (100166 0001-04 section 3.3.3 and table
/// 3-1). The core is not asleep then, and runs on.
#[test]
fn an_armv7m_core_runs_on_after_an_instruction_that_takes_no_cycles() {
    let (mut mcu, _) = m4_chip(
        thumb_asm!(
            "
                .syntax unified
                .cpu cortex-m4
                .word 0x20001000, main
                .thumb_func
            main:
                movw r0, #0
                movt r0, #0x2000
                ldr r1, [r0]
                str r1, [r0, #4]
                movs r2, #1
                nop
                it eq
                moveq r3, #1
                movs r4, #1
                b .
            "
        ),
        false,
    );
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.reg(2), mcu.cpu.reg(4)), (1, 1), "stopped at {:#x}", mcu.cpu.pc);
}

/// Counts its starts in the first word of RAM, and requests a system reset
/// on the first two, with AIRCR.SYSRESETREQ (DDI 0403E.e B3.2.6).
const M4_RESETS_ITSELF_TWICE: &[u8] = thumb_asm!(
    "
        .syntax unified
        .cpu cortex-m4
        .word 0x20001000, main
        .thumb_func
    main:
        movw r0, #0
        movt r0, #0x2000
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #3
        beq done
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        str r3, [r2]
    done:
        b .
    "
);

/// The chip's reset logic takes an ARMv7-M core's reset request, as it
/// takes an ARMv6-M core's.
#[test]
fn an_armv7m_cores_reset_request_restarts_the_program_once_the_chip_takes_it() {
    let (mut mcu, _) = m4_chip(M4_RESETS_ITSELF_TWICE, true);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    let ram = mcu.mem.region("ram").unwrap();
    assert_eq!(u32::from_le_bytes(ram[..4].try_into().unwrap()), 3);
}

/// Without reset logic to take it, the request faults.
#[test]
fn an_armv7m_cores_reset_request_that_no_peripheral_takes_is_unmodelled() {
    let (mut mcu, _) = m4_chip(M4_RESETS_ITSELF_TWICE, false);
    assert_eq!(
        mcu.run(1_000),
        Err(in_u1(ComponentFault::Unmodelled {
            what: "a system reset request (AIRCR.SYSRESETREQ)"
        }))
    );
}

/// A chip with an ARMv7-M core needs its vector table at address 0 too.
#[test]
fn a_chip_with_an_armv7m_core_without_memory_at_address_0_is_refused() {
    let mut builder = Builder::new("TEST", v7m::Config::cortex_m4f(), 1_000_000);
    builder.memory("ram", RAM, 0x1000, true, 0);
    assert_eq!(
        v7m::Standalone::new(builder).err(),
        Some(BuildError::Config {
            chip: "TEST".into(),
            why: "a Cortex-M core needs memory at 0x00000000 for its vector table".into(),
        })
    );
}

/// Has address 0 show the memory at the address that is written to it.
#[derive(Clone)]
struct ShowRegs;

impl MemoryMapped for ShowRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        addr: u32,
        bus: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        bus.memory(MemoryRequest::Show { at: 0, addr });
        Ok(())
    }
}

impl Registers for ShowRegs {}

#[test]
fn a_peripheral_changes_the_memory_that_an_alias_shows() {
    let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x800, true, 0);
    builder.peripheral("SHOW", LED, LED + 3, Async::new(ShowRegs, async |_| ()));
    let mut mcu = Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(BX_R4, EM_ARM).unwrap()).unwrap();
    mcu.write(LED, Size::Word, RAM).unwrap();
    mcu.write(4, Size::Word, 0x1234_5678).unwrap();
    assert_eq!(mcu.read(RAM + 4, Size::Word), Ok(0x1234_5678));
    // The RAM is smaller than the flash that 0 showed.
    assert!(mcu.read(0x800, Size::Word).is_err());
    mcu.write(LED, Size::Word, FLASH).unwrap();
    assert_eq!(mcu.read(0, Size::Word), Ok(0x2000_1000));
    // A part of the flash, up to its end.
    let word = mcu.read(FLASH + 4, Size::Word);
    mcu.write(LED, Size::Word, FLASH + 4).unwrap();
    assert_eq!(mcu.read(0, Size::Word), word);
    assert!(mcu.read(0xFF8, Size::Word).is_ok());
    assert!(mcu.read(0xFFC, Size::Word).is_err());
    _ = mcu.write(LED, Size::Word, 0x3000_0000);
    assert!(mcu.run(10).is_err());
}

/// A chip with an ARMv8-M core starts from the vector table that its config
/// names, without memory at address 0. It loads from a peripheral that answers
/// later and stores to one, and stops at a register of the core that has no
/// model, naming it.
#[test]
fn an_armv8m_core_in_a_chip_reaches_its_peripherals() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            movw r0, #0x3000
            movt r0, #0x4000
            ldr r2, [r0]
            movw r3, #0
            movt r3, #0x4000
            movs r1, #1
            str r1, [r3]
            movw r0, #0xEDFC
            movt r0, #0xE000
            str r1, [r0]
            b .
        "
    );
    let config = v8m::Config { init_vtor: FLASH, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let led = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(led, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral("SLOW", SLOW, SLOW + 3, Async::new(SlowRegs, answer_slowly));
        builder.pad("LED", led);
        builder
    });
    let id = v8m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v8m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let what = "the core's DEMCR";
    assert_eq!(mcu.run(1_000), Err(in_u1(ComponentFault::Unmodelled { what })));
    assert!(mcu.cpu.r[2] >= 25, "the read waited for the answer: {}", mcu.cpu.r[2]);
    let (at, level) = *mcu.nets().history(led).last().unwrap();
    assert_eq!(level, Level::High);
    assert!(at > us(u64::from(mcu.cpu.r[2])), "the store came after the answer");
}

/// A chip with an ARMv8-M core can have a peripheral on the private peripheral
/// bus from 0xE004_4000 on: 100230 0004-00 section B1.4 has accesses there on
/// the EPPB, outside the core.
#[test]
fn an_armv8m_core_reaches_the_chips_peripheral_on_its_private_bus() {
    const EXTERNAL: u32 = 0xE004_4000;
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE0044000
            movs r1, #1
            str r1, [r0]
            ldr r3, [r0]
            b .
        "
    );
    let config = v8m::Config { init_vtor: FLASH, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let led = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(led, Electrical::PLACEHOLDER);
        builder.peripheral("LED", EXTERNAL, EXTERNAL + 3, Led { driver, value: 0 });
        builder
    });
    let id = v8m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v8m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.r[3], 1);
    assert_eq!(mcu.nets().level(led), Level::High);
}

/// A chip with an ARMv8-M core with 85 interrupts, with the timer of
/// [`chip`] on IRQ 84, and [`ResetLogic`] if `reset_logic`.
fn m33_chip(elf: &[u8], reset_logic: bool) -> v8m::Standalone {
    let config = v8m::Config { irq_count: 85, init_vtor: FLASH, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let described = Described(move |_: &mut sim::Builder| {
        let timer =
            builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), count));
        builder.lines_place(timer, 84);
        if reset_logic {
            builder.unmapped("RESET", Async::new(ResetLogic, release_after_10_cycles));
        }
        builder
    });
    let id = v8m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v8m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    mcu
}

/// A peripheral's interrupt wakes a chip's ARMv8-M core from WFI, which runs
/// its handler and returns.
#[test]
fn a_peripheral_interrupt_wakes_a_sleeping_armv8m_core() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .org 4 * 100 // IRQ 84
            .word handler
            .org 0x200
            .thumb_func
        main:
            movw r0, #0x1000
            movt r0, #0x4000
            movw r2, #0xE108
            movt r2, #0xE000
            movs r1, #1
            lsls r3, r1, #20
            str r3, [r2] // enable IRQ 84 in NVIC_ISER2
            str r1, [r0] // start the timer
            wfi
            movs r5, #1
            b .
            .thumb_func
        handler:
            mrs r7, ipsr
            movs r6, #0
            str r6, [r0] // clear the request
            bx lr
        "
    );
    let mut mcu = m33_chip(elf, false);
    assert_eq!(mcu.run(10_000), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.ipsr, mcu.cpu.r[5], mcu.cpu.r[7]), (0, 1, 100));
    assert!(mcu.cycles() > 100, "the core slept while the timer counted");
}

/// Counts its starts in the first word of RAM, and requests a system reset
/// on the first two, with AIRCR.SYSRESETREQ (DDI 0553B.z section D1.2.3).
const M33_RESETS_ITSELF_TWICE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .thumb_func
    main:
        movw r0, #0
        movt r0, #0x2000
        ldr r1, [r0]
        adds r1, #1
        str r1, [r0]
        cmp r1, #3
        beq done
        ldr r2, =0xE000ED0C
        ldr r3, =0x05FA0004
        str r3, [r2]
    done:
        b .
    "
);

/// The chip's reset logic takes an ARMv8-M core's reset request. Without any,
/// it faults.
#[test]
fn an_armv8m_cores_reset_request_restarts_the_program_once_the_chip_takes_it() {
    let mut mcu = m33_chip(M33_RESETS_ITSELF_TWICE, true);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    let ram = mcu.mem.region("ram").unwrap();
    assert_eq!(u32::from_le_bytes(ram[..4].try_into().unwrap()), 3);
    let what = "a system reset request (AIRCR.SYSRESETREQ)";
    assert_eq!(
        m33_chip(M33_RESETS_ITSELF_TWICE, false).run(1_000),
        Err(in_u1(ComponentFault::Unmodelled { what }))
    );
}

/// Keeps the rights of the accesses to it, and has the first 32 bytes of the
/// RAM refuse Non-secure accesses and code while the bit of theirs is set in
/// what is written to [`LED`]. It answers those that are refused, with 0x55 or,
/// with bit 2 set there, with a bus error. With bit 3 it is the second 32
/// bytes.
#[derive(Clone, Default)]
struct BlockRegs(Arc<Mutex<Vec<(u32, Rights)>>>, bool);

impl MemoryMapped for BlockRegs {
    fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.0.lock().unwrap().push((addr, cx.rights()));
        if self.1 { Err(PeripheralFault::Refused { addr }) } else { Ok(0x55) }
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.0.lock().unwrap().push((addr, cx.rights()));
        if addr == LED {
            let unless = |refuses: bool| Allowed::by(|rights| rights.secure || !refuses);
            let block = Block { data: unless(value & 1 != 0), code: unless(value & 2 != 0) };
            let open = Block { data: unless(false), code: unless(false) };
            let blocks = if value & 8 != 0 { vec![open, block] } else { vec![block] };
            let partition = Some(Partition { size: 32, blocks });
            cx.memory(MemoryRequest::Partition { addr: RAM, partition });
            self.1 = value & 4 != 0;
        } else if self.1 {
            return Err(PeripheralFault::Refused { addr });
        }
        Ok(())
    }
}

impl Registers for BlockRegs {}

/// Where [`BlockRegs`] answers without a memory.
const BESIDE: u32 = RAM + 0x2000;

/// A chip whose ARMv8-M core has no Secure state, with [`BlockRegs`].
fn chip_in_blocks(elf: &[u8]) -> (v8m::Standalone, BlockRegs) {
    let config = v8m::Config { init_vtor: FLASH, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let regs = BlockRegs::default();
    let blocks = Async::new(regs.clone(), async |_| ());
    let id = builder.peripheral("BLOCKS", LED, LED + 3, blocks);
    builder.claim(id, RAM, RAM + 0xFFF);
    builder.claim(id, BESIDE, BESIDE + 0x1F);
    let mut mcu = v8m::Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    (mcu, regs)
}

/// The peripheral that has the address answers an access that the memory
/// refuses, and sees who makes it.
#[test]
fn an_access_that_a_memory_refuses_goes_to_the_peripheral_at_the_address() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, =0x20000000
            movs r2, #7
            str r2, [r1]
            movs r3, #1
            str r3, [r0] // refuse the data
            ldr r4, [r1]
            str r3, [r1, #4]
            ldrt r5, [r1, #28]
            str r2, [r1, #32]
            ldr r6, [r1, #32]
            movs r3, #0
            msr control, r2 // to unprivileged code
            isb
            str r3, [r0] // and take it again
            ldr r7, [r1]
            b .
        "
    );
    let (mut mcu, regs) = chip_in_blocks(elf);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    let [r4, r5, r6, r7] = [4, 5, 6, 7].map(|n| mcu.cpu.r[n]);
    assert_eq!((r4, r5, r6, r7), (0x55, 0x55, 7, 7));
    assert_eq!(mcu.read(RAM + 4, Size::Word), Ok(0), "the peripheral took the write");
    let privileged = Rights { secure: false, privileged: true };
    let user = Rights { secure: false, privileged: false };
    let expected = [
        (LED, privileged),
        (RAM, privileged),
        (RAM + 4, privileged),
        (RAM + 28, user),
        (LED, user),
    ];
    assert_eq!(*regs.0.lock().unwrap(), expected);
}

/// Runs the instruction at the address in `r12`, which has r1 at the second 32
/// bytes of the RAM. They answer with a bus error. Its handler keeps CFSR in
/// r8, BFAR in r9 and the address that it returns to in r10.
const REFUSED_ACCESSES: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main, 0, hard, 0, bus
        .thumb_func
    hard:
        b .
        .thumb_func
    bus:
        ldr r7, =0xE000ED28
        ldr r8, [r7]
        ldr r9, [r7, #16]
        ldr r10, [sp, #24]
        b .
        .thumb_func
    main:
        ldr r0, =0xE000ED24
        mov r1, #0x20000 // BUSFAULTENA
        str r1, [r0]
        ldr r0, =0x40000000
        ldr r1, =0x20000020
        movs r3, #13
        str r3, [r0]
        bx r12
        .ltorg
        .org 0x100
        ldr r4, [r1]
        b .
        .org 0x110
        str r4, [r1], #4
        b .
        .org 0x120
        ldm r1!, {r4, r5}
        b .
        .org 0x130
        stm r1!, {r4, r5}
        b .
        .org 0x140
        ldrd r4, r5, [r1], #8
        b .
        .org 0x150
        stmdb r1!, {r4, r5}
        b .
        .org 0x160
        ldmdb r1!, {r4, r5}
        b .
        .org 0x170
        ldrd r4, r5, [r1, #-4]
        b .
    "
);

/// The chip and what its run came to, with the instruction at `offset` of
/// [`REFUSED_ACCESSES`] and with `r1`.
fn refused(offset: u32, r1: u32) -> (v8m::Standalone, Result<Stop, Fault>) {
    let (mut mcu, _) = chip_in_blocks(REFUSED_ACCESSES);
    mcu.cpu.r[12] = FLASH + offset + 1;
    mcu.cpu.r[5] = 7;
    while mcu.cpu.pc & 0xFFF != offset {
        mcu.step().unwrap();
    }
    mcu.cpu.r[1] = r1;
    let result = mcu.run(1_000);
    (mcu, result)
}

/// PRECISERR and BFARVALID in CFSR (DDI 0553B.z section D1.2.7).
const PRECISE: u32 = 0x8200;

/// 100230 0004-00 section A1.4.1: "Load and store operations that both support
/// precise bus errors". The stacked return address is that of the instruction,
/// whose registers stay as they were.
#[test]
fn an_access_that_the_chip_refuses_raises_a_precise_bus_fault() {
    for offset in [0x100, 0x110, 0x120, 0x130, 0x140] {
        let (mcu, result) = refused(offset, RAM + 32);
        assert_eq!(result, Ok(Stop::Halted));
        let [r1, r4, r5, cfsr, bfar, from] = [1, 4, 5, 8, 9, 10].map(|n| mcu.cpu.r[n]);
        assert_eq!((cfsr, bfar, from, mcu.cpu.ipsr), (PRECISE, RAM + 32, FLASH + offset, 5));
        assert_eq!((r1, r4, r5), (RAM + 32, 0, 7));
    }
}

/// DDI 0553B.z section B3.27.5, R_TGGR: for a fault in a store multiple "the
/// Base register is restored to the original value". The words before the one
/// that is refused are stored.
#[test]
fn a_store_multiple_that_the_chip_refuses_half_way_keeps_its_base() {
    let (mut mcu, result) = refused(0x150, RAM + 36);
    assert_eq!(result, Ok(Stop::Halted));
    assert_eq!([1, 8, 9].map(|n| mcu.cpu.r[n]), [RAM + 36, PRECISE, RAM + 32]);
    assert_eq!(mcu.read(RAM + 28, Size::Word), Ok(0));
}

/// Some registers have their values by then, and one of them may be the base.
#[test]
fn a_load_of_several_registers_that_the_chip_refuses_half_way_stops_the_run() {
    for (offset, r1) in [(0x160, RAM + 36), (0x170, RAM + 32)] {
        let what = "a load of several registers that a bus error ends";
        let fault = ComponentFault::Unsupported { pc: FLASH + offset, what };
        assert_eq!(refused(offset, r1).1, Err(in_u1(fault)));
    }
}

/// Runs the instruction at the address in `r12` on an ARMv7-M core, with r1 at
/// a peripheral that refuses it, and SHCSR as r0. The handler of the BusFault
/// and the HardFault keeps CFSR in r8, BFAR in r9 if it is valid, and the
/// address that it returns to in r10.
const REFUSED_BY_V7M: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    "
        .word 0x20001000, main, 0, fault, 0, fault
        .thumb_func
    fault:
        ldr r7, =0xE000ED28
        ldr r8, [r7]
        tst r8, #0x8000
        it ne
        ldrne r9, [r7, #16]
        ldr r10, [sp, #24]
        b .
        .thumb_func
    main:
        ldr r2, =0xE000ED24
        str r0, [r2]
        movs r4, #9
        bx r12
        .ltorg
        .org 0x100
        ldr r4, [r1]
        b .
        .org 0x110
        str r4, [r1], #4
        movs r5, #1
        b .
        .org 0x120
        cpsid i
        str r4, [r1]
        movs r5, #1
        cpsie i
        movs r5, #2
        b .
        .org 0x130
        ldrd r4, r5, [r1]
        b .
    "
);

/// The chip and what its run came to, with the instruction at `offset` of
/// [`REFUSED_BY_V7M`], and the BusFault enabled if `enabled`.
fn refused_by_v7m(offset: u32, enabled: bool) -> (v7m::Standalone, Result<Stop, Fault>) {
    let config = v7m::Config { stop_on_hard_fault: false, ..v7m::Config::cortex_m4f() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).alias(0, "flash");
    builder.memory("ram", RAM, 0x1000, true, 0);
    let blocks = Async::new(BlockRegs(Arc::default(), true), async |_| ());
    builder.peripheral("BLOCKS", LED + 4, LED + 11, blocks);
    let mut mcu = v7m::Standalone::new(builder).unwrap();
    mcu.load(&elf_parse(REFUSED_BY_V7M, EM_ARM).unwrap()).unwrap();
    mcu.cpu.r[0] = u32::from(enabled) << 17;
    mcu.cpu.r[1] = LED + 4;
    mcu.cpu.r[12] = FLASH + offset + 1;
    let result = mcu.run(1_000);
    (mcu, result)
}

/// DDI 0403E.e sections B1.5.14 and B3.2.15: PRECISERR has the address in BFAR.
/// The stacked return address is that of the instruction.
#[test]
fn a_load_that_the_chip_refuses_is_a_precise_bus_fault_on_armv7m() {
    for (enabled, number) in [(true, 5), (false, 3)] {
        let (mcu, result) = refused_by_v7m(0x100, enabled);
        assert_eq!(result, Ok(Stop::Halted));
        assert_eq!([4, 8, 9, 10].map(|n| mcu.cpu.r[n]), [9, PRECISE, LED + 4, FLASH + 0x100]);
        assert_eq!(mcu.cpu.ipsr, number);
    }
}

/// DDI 0403E.e section B1.5.14: "Imprecise bus error caused by an explicit
/// memory access. The processor does not update the Bus Fault Address
/// Register." An nRF52840-QIAA-D had it of a store, in a HardFault as the
/// BusFault was disabled. The store is over by then.
#[test]
fn a_store_that_the_chip_refuses_is_an_imprecise_bus_fault_on_armv7m() {
    for (enabled, number) in [(true, 5), (false, 3)] {
        let (mcu, result) = refused_by_v7m(0x110, enabled);
        assert_eq!(result, Ok(Stop::Halted));
        assert_eq!([1, 5, 8, 10].map(|n| mcu.cpu.r[n]), [LED + 8, 0, 0x400, FLASH + 0x114]);
        assert_eq!(mcu.cpu.ipsr, number);
    }
}

/// DDI 0403E.e section B1.5.4: "Asynchronous faults are set to the Pending
/// state and, if enabled, are entered according to normal priority rules. They
/// are treated as HardFault exceptions when disabled."
#[test]
fn an_imprecise_bus_fault_waits_for_its_priority() {
    for (enabled, r5, number, from) in [(true, 1, 5, 0x128), (false, 0, 3, 0x124)] {
        let (mcu, result) = refused_by_v7m(0x120, enabled);
        assert_eq!(result, Ok(Stop::Halted));
        assert_eq!([5, 8, 10].map(|n| mcu.cpu.r[n]), [r5, 0x400, FLASH + from]);
        assert_eq!(mcu.cpu.ipsr, number);
    }
}

/// How far they get, and what of their registers changes, is not modelled.
#[test]
fn a_load_of_two_registers_that_the_chip_refuses_stops_the_run_on_armv7m() {
    let fault = PeripheralFault::Refused { addr: LED + 4 };
    let fault = ComponentFault::Peripheral { peripheral: "BLOCKS".into(), fault };
    assert_eq!(refused_by_v7m(0x130, true).1, Err(in_u1(fault)));
}

/// Stacking has a BusFault of its own, STKERR, that is not modelled. The stack
/// pointer is where the chip refuses the frame.
#[test]
fn stacking_that_the_chip_refuses_stops_the_run() {
    let (mut mcu, _) = chip_in_blocks(REFUSED_ACCESSES);
    mcu.cpu.r[12] = FLASH + 0x101;
    while mcu.cpu.pc & 0xFFF != 0x100 {
        mcu.step().unwrap();
    }
    mcu.cpu.r[1] = RAM + 32;
    mcu.cpu.set_sp(RAM + 64);
    let fault = PeripheralFault::Refused { addr: RAM + 32 };
    let fault = ComponentFault::Peripheral { peripheral: "BLOCKS".into(), fault };
    assert_eq!(mcu.run(1_000), Err(in_u1(fault)));
}

/// A peripheral sees who reads it, and who fetches from it.
#[test]
fn a_peripheral_sees_the_rights_of_a_read_and_of_a_fetch() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, =0x20002001
            movs r2, #1
            ldr r3, [r0]
            msr control, r2 // to unprivileged code
            isb
            ldr r3, [r0]
            bx r1
        "
    );
    let (mut mcu, regs) = chip_in_blocks(elf);
    let _ = mcu.run(40);
    let seen = regs.0.lock().unwrap();
    let of = |privileged| Rights { secure: false, privileged };
    assert_eq!(seen[..3], [(LED, of(true)), (LED, of(false)), (BESIDE, of(false))]);
    assert!(seen[3..].iter().all(|&(_, rights)| rights == of(false)), "{seen:x?}");
}

/// The core's fetch from a memory that refuses it stops the run.
#[test]
fn a_fetch_that_a_memory_refuses_stops_the_run() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40000000
            ldr r1, =0x20000000
            ldr r2, =0xE7FEE7FE // B .
            str r2, [r1]
            str r2, [r1, #32]
            movs r3, #2
            str r3, [r0]
            ldr r4, [r1]
            adds r1, #1
            adds r1, r5
            bx r1
        "
    );
    let what = "a fetch from memory that refuses code of its state or privilege";
    let refused = Err(in_u1(ComponentFault::Unmodelled { what }));
    for (offset, expected) in [(0, refused), (32, Ok(Stop::Halted))] {
        let (mut mcu, _) = chip_in_blocks(elf);
        mcu.cpu.r[5] = offset;
        assert_eq!(mcu.run(1_000), expected);
        assert_eq!(mcu.cpu.r[4], 0xE7FE_E7FE, "data goes by its own rule");
    }
}

/// The vector table of an ARMv8-M core is where the chip says, with memory
/// there or not.
#[test]
fn a_chip_with_an_armv8m_core_without_memory_at_its_vector_table_is_refused() {
    let config = v8m::Config { init_vtor: FLASH, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("ram", 0, 0x1000, true, 0);
    assert_eq!(
        v8m::Standalone::new(builder).err(),
        Some(BuildError::Config {
            chip: "TEST".into(),
            why: "a Cortex-M core needs memory at 0x08000000 for its vector table".into(),
        })
    );
}

/// A store to a bit-band alias reads a peripheral's word and writes it back in
/// the one cycle of the store: 100166 0001-04 section 3.7.1, "an atomic
/// read-modify-write operation".
#[test]
fn a_store_to_a_bit_band_alias_reads_and_writes_a_peripheral_in_one_cycle() {
    let alias = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .thumb_func
        main:
            mov.w r0, #0x42000000
            mov.w r2, #0x40000000
            movs r1, #6
            str r1, [r2]
            movs r1, #1
            str r1, [r0]
            ldr r3, [r2]
            b .
        "
    );
    let plain = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .thumb_func
        main:
            mov.w r0, #0x40000000
            mov.w r2, #0x40000000
            movs r1, #6
            str r1, [r2]
            movs r1, #7
            str r1, [r0]
            ldr r3, [r2]
            b .
        "
    );
    let [alias, plain] = [alias, plain].map(|elf| {
        let (mut mcu, led) = m4_chip(elf, false);
        assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.reg(3), 7);
        mcu.nets().history(led).last().copied().unwrap()
    });
    assert_eq!(alias.1, Level::High);
    assert_eq!(alias, plain);
}

/// A chip with an ARMv7-M core can have a peripheral on the private peripheral
/// bus, from 0xE004_2000 to 0xE00F_EFFF, which DDI 0403E.e table C1-1 has as
/// IMPLEMENTATION DEFINED: ST's DBGMCU is there.
#[test]
fn an_armv7m_core_reaches_the_chips_peripheral_on_its_private_bus() {
    const VENDOR: u32 = 0xE004_2000;
    let mut builder = Builder::new("TEST", v7m::Config::cortex_m4f(), 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", VENDOR, VENDOR + 3, Led { driver, value: 0 });
        builder.pad("LED", net);
        builder
    });
    let id = v7m::Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v7m::Standalone { sim, id, rails };
    let elf = thumb_asm!(
        "
            .syntax unified
            .cpu cortex-m4
            .word 0x20001000, main
            .thumb_func
        main:
            movw r0, #0x2000
            movt r0, #0xE004
            movs r1, #1
            str r1, [r0]
            ldr r3, [r0]
            b .
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.reg(3), 1);
    assert_eq!(mcu.nets().level(mcu.pad("LED").unwrap()), Level::High);
}

/// A segment of an image may go on from one memory into the one after it, but
/// not beyond.
#[test]
fn a_segment_loads_into_adjacent_memories() {
    let build = || {
        let mut builder = Builder::new("TEST", Config::cortex_m0plus(), 1_000_000);
        builder.memory("flash", FLASH, 0x1000, false, 0xFF).alias(0, "flash");
        builder.memory("low", RAM, 0x10, true, 0).memory("high", RAM + 0x10, 0x10, true, 0);
        Standalone::new(builder).unwrap()
    };
    let data = |len: u32| (1..=len).map(|byte| byte as u8).collect::<Vec<_>>();
    let mut mcu = build();
    mcu.load(&[Segment { addr: RAM + 0x0C, data: data(20) }]).unwrap();
    for (addr, word) in [(0x08, 0), (0x0C, 0x0403_0201), (0x10, 0x0807_0605), (0x1C, 0x1413_1211)] {
        assert_eq!(mcu.read(RAM + addr, Size::Word), Ok(word), "{addr:#x}");
    }
    let error = build().load(&[Segment { addr: RAM + 0x0C, data: data(21) }]).unwrap_err();
    assert_eq!(error, microsim_loader::LoadError::OutOfRange { addr: RAM + 0x0C, len: 21 });
}

/// A coprocessor that finds something, and stalls the core.
#[derive(Debug)]
struct Alarm(bool);

impl v8m::Coprocessor for Alarm {
    fn reset(&mut self) {}

    fn execute(
        &mut self,
        _: v8m::Instruction,
        _: v8m::Context,
    ) -> Result<v8m::Outcome, ComponentFault> {
        Ok(v8m::Outcome::Stall(None))
    }

    fn finding(&mut self) -> Option<(FindingKind, &'static str)> {
        std::mem::take(&mut self.0).then_some((FindingKind::Assertion, "a coprocessor"))
    }
}

/// What a coprocessor of the chip finds is the chip's finding, also while it
/// stalls the core.
#[test]
fn a_coprocessor_reports_a_finding() {
    let elf = thumb_asm!(
        cpu = "cortex-m33",
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0xE000ED88
            movs r1, #3
            str r1, [r0]
            cdp p0, #0, c0, c0, c0, #0
            b .
        "
    );
    let coprocessors =
        || vec![v8m::Port { number: 0, secure_only: false, coprocessor: Box::new(Alarm(true)) }];
    let config = v8m::Config { init_vtor: FLASH, coprocessors, ..v8m::Config::cortex_m33() };
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let id = v8m::Mcu::builder("U1", builder).rails(rails).build(&mut sim).unwrap();
    let mut mcu = v8m::Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        mcu.run(1_000)
    else {
        panic!("no finding")
    };
    assert_eq!((kind, by), (FindingKind::Assertion, "a coprocessor"));
    mcu.sim.allow(FindingKind::Assertion);
    mcu.run(1_000).unwrap();
    assert_eq!(mcu.sim.findings().len(), 1);
}
