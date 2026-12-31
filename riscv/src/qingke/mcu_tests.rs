//! The generic chip in a simulation, with test peripherals: an LED register
//! that drives a net, one that answers slowly, and a timer. The clock runs at 1
//! MHz, so a cycle is a microsecond. The cycles are the core's provisional
//! ones.

use microsim_core::chip::{BuildError, SecondCore, Wiring};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Peripheral, Reset};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, PeripheralFault};
use microsim_loader::{EM_RISCV, elf_parse};

use super::{Builder, Config, Describe, Mcu, Standalone};
use crate::Size;

const FLASH: u32 = 0x0800_0000;
const RAM: u32 = 0x2000_0000;
const LED: u32 = 0x4000_0000;
const SLOW: u32 = 0x4000_3000;
const TIMER: u32 = 0x4000_4000;

const A1: usize = 11;
const A2: usize = 12;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32ec_zicsr_zifencei", $text)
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

/// A register that takes 25 cycles to answer. A read reads the cycle of the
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

/// A timer that sends an event the written number of cycles after the write,
/// and requests interrupt 16 until the next write.
#[derive(Clone, Default)]
struct TimerRegs {
    cycles: u64,
    flag: bool,
}

impl MemoryMapped for TimerRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        *self = TimerRegs { cycles: value.into(), flag: false };
        Ok(())
    }
}

impl Registers for TimerRegs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.flag) << 16
    }
}

async fn time(cx: Cx<TimerRegs>) {
    loop {
        let cycles = cx.regs(|regs| std::mem::take(&mut regs.cycles));
        if cycles == 0 {
            cx.written().await;
            continue;
        }
        cx.clocks(cycles).await;
        cx.access(|regs, bus| {
            regs.flag = true;
            bus.event_send();
        });
    }
}

/// Something that has work to do every 1,000,003 cycles, so that the chip never
/// halts.
async fn tick(cx: Cx<SlowRegs>) {
    loop {
        cx.clocks(1_000_003).await;
    }
}

/// A chip without peripherals.
fn plain() -> Builder {
    let mut builder = Builder::new("TEST", Config { reset_vector: 0, vectors: 39 }, 1_000_000);
    builder
        .memory("flash", FLASH, 0x1000, false, 0xFF)
        .alias(0, "flash")
        .memory("ram", RAM, 0x1000, true, 0);
    builder
}

/// The chip with the peripherals, and a program in its flash, reset. Returns it
/// and the LED's net. The program has the addresses of the LED and of the slow
/// register in a0 and a3 once it has run `lui` for each.
fn chip(elf: &[u8]) -> (Standalone, NetId) {
    chip_with(elf, false)
}

/// The chip of [`chip`], with [`tick`] if `ticks`.
fn chip_with(elf: &[u8], ticks: bool) -> (Standalone, NetId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let mut builder = plain();
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver, value: 0 });
        builder.peripheral("SLOW", SLOW, SLOW + 3, Async::new(SlowRegs, answer_slowly));
        builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), time));
        if ticks {
            builder.unmapped("TICK", Async::new(SlowRegs, tick));
        }
        builder.pad("LED", net);
        builder
    });
    let id = Mcu::builder("U1", described).rails(rails).build(&mut sim).unwrap();
    let mut mcu = Standalone { sim, id, rails };
    mcu.load(&elf_parse(elf, EM_RISCV).unwrap()).unwrap();
    let net = mcu.pad("LED").unwrap();
    (mcu, net)
}

/// The fault `fault` in the chip.
fn in_u1(fault: ComponentFault) -> Fault {
    let component = Component { reference: "U1".into(), value: Some("TEST".into()) };
    Fault::Component { component, fault }
}

fn us(us: u64) -> Time {
    Time::from_us(us)
}

#[test]
fn a_peripheral_write_takes_effect_at_the_end_of_its_cycle() {
    let (mut mcu, led) = chip(asm!(
        "
        lui a0, 0x40000
        li a1, 1
        sw a1, 0(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // SW takes cycles 2 and 3. Its access is in the last and takes effect at
    // the edge that ends it.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(4), Level::High)));
}

#[test]
fn an_instruction_waits_for_a_peripheral_that_answers_later() {
    let (mut mcu, led) = chip(asm!(
        "
        lui a0, 0x40000
        lui a3, 0x40003
        lw a2, 0(a3)
        sw a2, 0(a3)
        li a1, 1
        sw a1, 0(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // The access of LW is in cycle 3. The answer comes 25 cycles later, and the
    // instruction ends a cycle after that, at 29. SW writes at 31, and ends
    // with the answer at 56. The last one writes at the end of its second
    // cycle.
    assert_eq!(mcu.cpu.x(A2), 28);
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(59), Level::High)));
}

#[test]
fn a_run_can_end_while_an_instruction_waits_for_its_answer() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a3, 0x40003
        lw a2, 0(a3)
        j .
        "
    ));
    assert_eq!(mcu.run_until(us(10)), Ok(Stop::Deadline));
    assert_eq!((mcu.now(), mcu.cpu.x(A2)), (us(10), 0));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A2), 27);
}

#[test]
fn time_passes_in_a_loop_that_changes_nothing() {
    for elf in [asm!("j ."), asm!(".option norvc\nj ."), asm!("beqz x0, .")] {
        assert_eq!(chip(elf).0.run(1_000), Ok(Stop::Halted));
        let (mut mcu, _) = chip_with(elf, true);
        // Too long to go round one by one within the test.
        assert_eq!(mcu.run_until(Time::from_ms(3_600_000)), Ok(Stop::Deadline));
        assert_eq!(mcu.now(), Time::from_ms(3_600_000));
    }
}

#[test]
fn time_passes_while_the_core_sleeps() {
    let (mut mcu, led) = chip_with(
        asm!(
            "
        wfi
        lui a0, 0x40000
        li a1, 1
        sw a1, 0(a0)
        j .
        "
        ),
        true,
    );
    assert_eq!(mcu.run_until(us(1_000_000)), Ok(Stop::Deadline));
    assert_eq!(mcu.now(), us(1_000_000));
    // Nothing woke it.
    assert!(!mcu.nets().history(led).iter().any(|&(_, level)| level == Level::High));
}

/// The time that a loop skips counts for SysTick too.
#[test]
fn systick_counts_while_a_peripheral_keeps_the_core_waiting() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0xe000f
        lui a3, 0x40003
        li a1, 5
        sw a1, 0(a0)
        lw a2, 0(a3)
        lw a1, 8(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // It starts at the end of the SW, at 5. The first LW reads at 6 and has its
    // answer at 31, so that the second starts at 32 and reads at 33.
    assert_eq!((mcu.cpu.x(A2), mcu.cpu.x(A1)), (31, 28));
}

// ---- interrupts and sleep ----

/// The timer's interrupt wakes the core, which runs its handler, and reaches it
/// in a loop that changes nothing.
#[test]
fn a_peripherals_interrupt_reaches_a_core_that_sleeps_or_spins() {
    let sleeping = asm!(
        "
        lui a0, 0xe000e
        lui a3, 0x40004
        la a1, handler
        csrw mtvec, a1
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrsi mstatus, 8
        li a1, 1000
        sw a1, 0(a3)
        wfi
        j .
        .balign 4
        handler:
        sw zero, 0(a3)
        csrr a2, mcause
        lui a0, 0x40000
        li a1, 1
        sw a1, 0(a0)
        mret
        "
    );
    let spinning = asm!(
        "
        lui a0, 0xe000e
        lui a3, 0x40004
        la a1, handler
        csrw mtvec, a1
        lui a1, 0x10
        sw a1, 0x100(a0)
        csrsi mstatus, 8
        li a1, 1000
        sw a1, 0(a3)
        j .
        .balign 4
        handler:
        sw zero, 0(a3)
        csrr a2, mcause
        lui a0, 0x40000
        li a1, 1
        sw a1, 0(a0)
        mret
        "
    );
    for (elf, name) in [(sleeping, "sleeping"), (spinning, "spinning")] {
        let (mut mcu, led) = chip(elf);
        assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted), "{name}");
        assert_eq!(mcu.cpu.x(A2), 0x8000_0010, "{name}");
        assert_eq!(mcu.cpu.nesting(), 0, "{name}");
        let history = mcu.nets().history(led);
        let (rise, _) = history.iter().find(|&&(_, level)| level == Level::High).unwrap();
        assert!((us(1_010)..us(1_035)).contains(rise), "{name}: {rise:?}");
    }
}

/// QingKeV2_Processor_Manual V1.3, section 5.2: an event ends WFI with
/// WFITOWFE, "when there is no need to configure the interrupt controller".
#[test]
fn a_peripherals_event_ends_a_wait_for_one() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0xe000f
        lui a3, 0x40004
        li a1, 8
        sw a1, -0x2f0(a0)
        li a1, 5
        sw a1, 0(a0)
        li a1, 1000
        sw a1, 0(a3)
        wfi
        lw a2, 8(a0)
        j .
        "
    ));
    assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted));
    assert!((1_000..1_010).contains(&mcu.cpu.x(A2)), "{}", mcu.cpu.x(A2));
}

/// The core wakes for SysTick by itself, with nothing else to wake the chip.
#[test]
fn systick_wakes_a_chip_that_sleeps() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0xe000e
        lui a4, 0xe000f
        lui a1, 0x1
        sw a1, 0x100(a0)
        lui a1, 0x10
        sw a1, 0x10(a4)
        li a1, 7
        sw a1, 0(a4)
        wfi
        lw a2, 8(a4)
        j .
        "
    ));
    assert_eq!(mcu.run_until(us(1_000_000)), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A2), 0x1_0001);
}

/// Something on the chip has to serve the request for a reset, as the reset
/// logic of a real chip does.
#[test]
fn a_reset_request_that_nothing_serves_stops_the_run() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0xe000e
        li a1, 0xbeef0080
        sw a1, 0x48(a0)
        j .
        "
    ));
    let what = "a system reset request (PFIC_CFGR.RESETSYS or PFIC_SCTLR.SYSRESET)";
    assert_eq!(mcu.run(10), Err(in_u1(ComponentFault::Unmodelled { what })));
}

#[test]
fn an_illegal_instruction_stops_the_run() {
    let (mut mcu, _) = chip(asm!(".half 0"));
    let fault = ComponentFault::InvalidOpcode { pc: 0, opcode: 0 };
    assert_eq!(mcu.run(10), Err(in_u1(fault)));
}

#[test]
fn an_access_where_nothing_is_stops_the_run() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0x50000
        lw a0, 0(a0)
        "
    ));
    let fault = ComponentFault::BadDataAddress { addr: 0x5000_0000 };
    assert_eq!(mcu.run(10), Err(in_u1(fault)));
}

#[test]
fn a_jump_out_of_memory_stops_the_run() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0x50000
        jr a0
        "
    ));
    let fault = ComponentFault::BadProgramAddress { word_addr: 0x5000_0000 };
    assert_eq!(mcu.run(10), Err(in_u1(fault)));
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
    let mut builder = Builder::new("TEST", Config { reset_vector: 0, vectors: 39 }, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF);
    assert_eq!(refused(builder), "the core starts at 0x00000000, where there is no memory");
}

#[test]
fn a_vector_table_without_the_cores_own_entries_is_refused() {
    let mut builder = Builder::new("TEST", Config { reset_vector: 0, vectors: 15 }, 1_000_000);
    builder.memory("flash", 0, 0x1000, false, 0xFF);
    assert_eq!(refused(builder), "the vector table of a QingKe V2A has 16 to 64 entries");
}

#[test]
fn a_second_core_and_one_that_is_heard_are_refused() {
    let mut builder = plain();
    builder.second_core(SecondCore::default());
    assert_eq!(refused(builder), "a second core is not modelled for a QingKe V2A");
    let mut builder = plain();
    let hearer = builder.unmapped("HEARER", Async::new(SlowRegs, answer_slowly));
    builder.hears_core(hearer);
    assert_eq!(refused(builder), "a peripheral hears the core, but a QingKe V2A tells it nothing");
}
