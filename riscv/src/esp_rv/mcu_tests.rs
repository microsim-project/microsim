//! The generic chip in a simulation, with test peripherals: an LED register
//! that drives a net, one that answers slowly, a timer, and a flash that code
//! runs from. The clock runs at 1 MHz, so a cycle is a microsecond. The cycles
//! are the core's provisional ones.

use microsim_core::chip::{BuildError, SecondCore, Wiring};
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, PeekCx, Peripheral, Reset};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{self, Sim, Stop, Time};
use microsim_core::{Component, ComponentFault, Fault, FindingKind, PeripheralFault};
use microsim_loader::{EM_RISCV, Segment, elf_parse};

use super::{Builder, Describe, Mcu, Standalone, mcu};
use crate::Size;

const FLASH: u32 = 0x4200_0000;
const RAM: u32 = 0x3FC8_0000;
const LED: u32 = 0x6000_0000;
const SLOW: u32 = 0x6000_1000;
const TIMER: u32 = 0x6000_2000;
const RESTART: u32 = 0x6000_3000;
/// The window of the flash that answers as a peripheral.
const WINDOW: u32 = 0x4300_0000;

const MATRIX: u32 = 0x600C_2000;
const ASSIST: u32 = 0x600C_E000;
const IRAM: u32 = 0x4038_0000;

const A1: usize = 11;
const A2: usize = 12;
const A3: usize = 13;
const A4: usize = 14;
const A5: usize = 15;
const A6: usize = 16;

macro_rules! asm {
    ($text:literal) => {
        microsim_asm::riscv_asm!(march = "rv32im_zicsr_zifencei", base = "0x42000000", $text)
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
}

impl MemoryMapped for Led {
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
        cx.drive(self.driver, if value & 1 != 0 { Drive::High } else { Drive::Low });
        Ok(())
    }
}

impl Peripheral for Led {
    fn poll(&mut self, _: &mut BusCx) {}

    fn reset(&mut self, _: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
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

/// A timer that requests interrupt 7 the written number of cycles after the
/// write, until the next write.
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
        u64::from(self.flag) << 7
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
        cx.regs(|regs| regs.flag = true);
    }
}

/// Resets the core alone the written number of cycles after the write, or at
/// once. A read reads how many writes there were.
#[derive(Clone, Default)]
struct RestartRegs {
    after: Option<u64>,
    writes: u32,
}

impl MemoryMapped for RestartRegs {
    fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        Ok(self.writes)
    }

    fn write(
        &mut self,
        _: u32,
        _: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.writes += 1;
        match value {
            0 => cx.core_restart(0),
            cycles => self.after = Some(cycles.into()),
        }
        Ok(())
    }
}

impl Registers for RestartRegs {}

async fn restart(cx: Cx<RestartRegs>) {
    loop {
        let Some(cycles) = cx.regs(|regs| regs.after.take()) else {
            cx.written().await;
            continue;
        };
        cx.clocks(cycles).await;
        cx.access(|_, bus| bus.core_restart(0));
    }
}

/// The program in the window: `li a2, 5` and `jr ra`.
const WINDOW_CODE: [u32; 2] = [0x0050_0613, 0x0000_8067];

/// The flash behind the window, which answers whole words, 10 cycles later the
/// first time.
#[derive(Clone, Default)]
struct WindowRegs {
    cached: [bool; 2],
}

fn window_index(addr: u32) -> usize {
    (addr - WINDOW) as usize / 4
}

impl MemoryMapped for WindowRegs {
    fn peek(&self, addr: u32, size: Size, _: &PeekCx) -> Option<u32> {
        let index = window_index(addr);
        let word = self.cached[index].then_some(WINDOW_CODE[index])?;
        Some(word >> (8 * (addr & 3)) & (u64::MAX >> (64 - 8 * size.bytes())) as u32)
    }

    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        assert_eq!(size, Size::Word);
        cx.defer()?;
        self.cached[window_index(addr)] = true;
        Ok(0)
    }

    fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a write to the window" })
    }
}

impl Registers for WindowRegs {}

async fn fill(cx: Cx<WindowRegs>) {
    loop {
        let access = cx.deferred().await;
        cx.clocks(10).await;
        cx.answer(access, Ok(0));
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
    let mut config = mcu::Config::new(super::Config::new(FLASH));
    config.code.push(WINDOW..=WINDOW + 7);
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    builder
}

/// The chip with the peripherals, and a program in its flash, reset. Returns it
/// and the LED's net.
fn chip(elf: &[u8]) -> (Standalone, NetId) {
    chip_with(elf, false)
}

/// The chip of [`chip`], with [`tick`] if `ticks`.
fn chip_with(elf: &[u8], ticks: bool) -> (Standalone, NetId) {
    chip_of(plain(), elf, ticks)
}

/// The chip of [`chip`] with the interrupt matrix, and with the memory `ram` on
/// an instruction bus too.
fn chip_with_matrix(elf: &[u8]) -> (Standalone, NetId) {
    let mut core = super::Config::new(FLASH);
    core.instruction_bus = Some((IRAM, IRAM + 0xFFF));
    let mut config = mcu::Config::new(core);
    config.matrix = Some(MATRIX);
    config.assist = Some(mcu::AssistConfig { base: ASSIST, source: 54, gate: None });
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("iram", IRAM, 0x1000, true, 0);
    chip_of(builder, elf, false)
}

/// The chip of `builder` with the peripherals, and with [`tick`] if `ticks`.
fn chip_of(mut builder: Builder, elf: &[u8], ticks: bool) -> (Standalone, NetId) {
    let mut sim = Sim::new();
    let rails = sim.rails_add("VCC", "GND");
    let net = sim.net_add("LED");
    let described = Described(move |sim: &mut sim::Builder| {
        let driver = sim.driver_add(net, Electrical::PLACEHOLDER);
        builder.peripheral("LED", LED, LED + 3, Led { driver });
        builder.peripheral("SLOW", SLOW, SLOW + 3, Async::new(SlowRegs, answer_slowly));
        builder.peripheral("TIMER", TIMER, TIMER + 3, Async::new(TimerRegs::default(), time));
        let restarts = Async::new(RestartRegs::default(), restart);
        builder.peripheral("RESTART", RESTART, RESTART + 3, restarts);
        let window = Async::new(WindowRegs::default(), fill);
        builder.peripheral("WINDOW", WINDOW, WINDOW + 7, window);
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
    let (mut mcu, led) = chip(asm!("lui a0, 0x60000\nli a1, 1\nsw a1, 0(a0)\nj ."));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // SW is in cycle 2, and its access takes effect at the edge that ends it.
    assert_eq!(mcu.nets().history(led).last(), Some(&(us(3), Level::High)));
}

#[test]
fn an_instruction_waits_for_a_peripheral_that_answers_later() {
    let (mut mcu, led) = chip(asm!(
        "
        lui a0, 0x60000
        lui a3, 0x60001
        lw a2, 0(a3)
        sw a2, 0(a3)
        li a1, 1
        sw a1, 0(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // The access of LW is in cycle 2, and its answer comes 25 cycles later.
    assert_eq!(mcu.cpu.x(A2), 27);
    let (lit, _) = *mcu.nets().history(led).last().unwrap();
    assert_eq!(lit, us(57));
}

/// The bus has a quarter of the CPU's clock. A store takes 2 cycles of the CPU
/// and 1 of the bus, and ends at an edge of the bus. The next instruction runs
/// meanwhile, and the one after it waits, as does one that uses what a load
/// reads.
#[test]
fn the_core_waits_for_an_access_that_takes_longer() {
    let elf = asm!(
        "
        csrwi 0x7e0, 1
        lui a0, 0x60000
        sw zero, 0(a0)
        csrr a1, 0x7e2
        csrr a2, 0x7e2
        lw a3, 0(a0)
        add a3, a3, a3
        csrr a4, 0x7e2
        j .
        "
    );
    let mut config = mcu::Config::new(super::Config::new(FLASH));
    config.bus_hz = 250_000;
    let wait = mcu::Wait { core: 2, bus: 1 };
    config.waits.push(mcu::Waits { addresses: LED..=LED + 3, load: wait, store: wait });
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF).memory("ram", RAM, 0x1000, true, 0);
    let (mut mcu, _) = chip_of(builder, elf, false);
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    // The store runs in cycle 2, and is on the bus from 3 to 9, so to 12. The
    // load runs in cycle 13, and is on the bus from 14 to 20.
    assert_eq!([A1, A2, A4].map(|n| mcu.cpu.x(n)), [3, 12, 21]);
}

/// A peripheral resets the core and nothing else, by the core's own write or
/// while it goes round in a loop: the peripheral keeps its count. The interrupt
/// matrix is reset with the core, as on an ESP32-C3 of revision 0.4.
#[test]
fn a_peripheral_resets_the_core_alone() {
    for after in [0, 50] {
        let (mut mcu, led) = chip_with_matrix(asm!(
            "
            lui a0, 0x60003
            lw a1, 0(a0)
            lui a4, 0x600C2
            lw a5, 200(a4)
            bnez a1, 1f
            li a2, 1
            sw a2, 200(a4)
            lui a3, 0x60000
            sw a2, 0(a3)
            lui a3, 0x40380
            lw a2, 0(a3)
            sw a2, 0(a0)
            j .
            1: j .
            "
        ));
        mcu.load(&[Segment { addr: IRAM, data: vec![after, 0, 0, 0] }]).unwrap();
        assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
        assert_eq!(mcu.cpu.x(A1), 1);
        // The registers of the CPU are those of its reset.
        assert_eq!(mcu.cpu.x(A2), 0);
        assert_eq!(mcu.cpu.x(A5), 0);
        assert_eq!(mcu.nets().level(led), Level::High);
    }
}

/// A fetch from a peripheral waits for the word, and then starts again.
#[test]
fn code_runs_from_a_peripheral() {
    let (mut mcu, _) = chip(asm!(
        "
        lui a0, 0x43000
        jalr a0
        jalr a0
        j .
        "
    ));
    assert_eq!(mcu.run(1_000), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A2), 5);
    // Two words take a wait the first time, and none the second time.
    let now = mcu.now();
    assert!((us(34)..us(45)).contains(&now), "{now:?}");
}

#[test]
fn time_passes_in_a_loop_that_changes_nothing() {
    for elf in [asm!("j ."), asm!(".option rvc\nc.j .")] {
        assert_eq!(chip(elf).0.run(1_000), Ok(Stop::Halted));
        let (mut mcu, _) = chip_with(elf, true);
        // Too long to go round one by one within the test.
        assert_eq!(mcu.run_until(Time::from_ms(3_600_000)), Ok(Stop::Deadline));
        assert_eq!(mcu.now(), Time::from_ms(3_600_000));
    }
}

/// The performance counter has the jumps of a loop that the simulation skips.
#[test]
fn the_counter_counts_the_jumps_that_are_skipped() {
    let (mut mcu, _) = chip(asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        csrwi 0x7e0, 2
        csrwi 0x7e2, 0
        lui a3, 0x60002
        li a1, 3000
        sw a1, 0(a3)
        csrsi mstatus, 8
        j .
        .balign 256
        vectors:
        .org vectors + 4 * 7
        csrr a2, 0x7e2
        sw zero, 0(a3)
        j .
        "
    ));
    assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted));
    // A jump takes 2 cycles.
    assert!((1_500..1_510).contains(&mcu.cpu.x(A2)), "{}", mcu.cpu.x(A2));
}

/// The timer's interrupt wakes the core, which runs its handler.
#[test]
fn a_peripherals_interrupt_wakes_the_core() {
    let (mut mcu, led) = chip(asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        lui a3, 0x60002
        li a1, 1000
        sw a1, 0(a3)
        csrsi mstatus, 8
        wfi
        j .
        .balign 256
        vectors:
        .org vectors + 4 * 7
        sw zero, 0(a3)
        csrr a1, mcause
        lui a0, 0x60000
        li a2, 1
        sw a2, 0(a0)
        mret
        "
    ));
    assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A1), 0x8000_0007);
    let (lit, _) = *mcu.nets().history(led).last().unwrap();
    assert!((us(1_010)..us(1_030)).contains(&lit), "{lit:?}");
}

/// The timer's source 7 is mapped to interrupt 12, which wakes the core with a
/// latency of 4 cycles.
#[test]
fn the_matrix_maps_a_peripherals_interrupt() {
    let program = asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        lui a0, 0x600C2
        li a1, 12
        sw a1, 4 * 7(a0)
        li a1, 1 << 12
        sw a1, 0x104(a0)
        li a1, 1
        sw a1, 0x118 + 4 * 11(a0)
        lui a3, 0x60002
        li a1, 1000
        sw a1, 0(a3)
        csrsi mstatus, 8
        wfi
        j .
        .balign 256
        vectors:
        .org vectors + 4 * 12
        lw a2, 0xF8(a0)
        sw zero, 0(a3)
        csrr a1, mcause
        lui a0, 0x60000
        li a4, 1
        sw a4, 0(a0)
        mret
        "
    );
    let (mut mcu, led) = chip_with_matrix(program);
    assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (0x8000_000C, 1 << 7));
    let (lit, _) = *mcu.nets().history(led).last().unwrap();
    assert!((us(1_014)..us(1_050)).contains(&lit), "{lit:?}");
}

/// The handler clears an interrupt of the edge type in the controller, while
/// its source still requests it.
#[test]
fn an_edge_interrupt_is_cleared_in_the_controller() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        lui a0, 0x600C2
        li a1, 12
        sw a1, 4 * 7(a0)
        li a1, 1 << 12
        sw a1, 0x104(a0)
        sw a1, 0x108(a0)
        li a4, 1
        sw a4, 0x118 + 4 * 11(a0)
        lui a3, 0x60002
        li a2, 0
        sw a4, 0(a3)
        csrsi mstatus, 8
        wait:
        beqz a2, wait
        nop
        nop
        nop
        nop
        j .
        .balign 256
        vectors:
        .org vectors + 4 * 12
        sw a1, 0x10C(a0)
        sw zero, 0x10C(a0)
        addi a2, a2, 1
        mret
        "
    ));
    assert_eq!(mcu.run_until(us(10_000)), Ok(Stop::Halted));
    assert_eq!(mcu.cpu.x(A2), 1);
}

/// ESP32-C3 TRM 1.4, section 3.3.1, has the CPU access data via the instruction
/// bus "only in 4-byte aligned manner". On a chip of revision 0.4 loads and
/// stores of each size and at each address work there, in its SRAM.
#[test]
fn the_instruction_bus_takes_each_load_and_store() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
        lui a0, 0x40380
        li a1, 0x44332211
        sw a1, 1(a0)
        sb a1, 6(a0)
        sh a1, 7(a0)
        lw a2, 2(a0)
        lhu a3, 7(a0)
        lbu a4, 4(a0)
        j .
        "
    ));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    let read = [A2, A3, A4].map(|n| mcu.cpu.x(n));
    assert_eq!(read, [0x0044_3322, 0x2211, 0x44]);
}

#[test]
fn what_goes_astray_stops_the_run() {
    let cases = [
        (
            asm!("lui a0, 0x50000\nlw a0, 0(a0)"),
            ComponentFault::BadDataAddress { addr: 0x5000_0000 },
        ),
        // A peripheral that code does not run from.
        (
            asm!("lui a0, 0x60000\njr a0"),
            ComponentFault::BadProgramAddress { word_addr: 0x6000_0000 },
        ),
    ];
    for (elf, fault) in cases {
        assert_eq!(chip(elf).0.run(10), Err(in_u1(fault)));
    }
}

/// It is a finding, and traps if the simulation allows that.
#[test]
fn an_illegal_instruction_is_a_finding() {
    let elf = asm!(
        "
        la a0, vectors
        csrw mtvec, a0
        .word 0
        .balign 256
        vectors:
        csrr a1, mcause
        csrr a2, mepc
        j .
        "
    );
    let Err(Fault::Component { fault: ComponentFault::Finding { kind, by, .. }, .. }) =
        chip(elf).0.run(100)
    else {
        panic!("the run stops with a finding");
    };
    assert_eq!((kind, by), (FindingKind::IllegalInstruction, "an ESP-RISC-V CPU"));
    let (mut mcu, _) = chip(elf);
    mcu.sim.allow(FindingKind::IllegalInstruction);
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (2, FLASH + 12));
    assert_eq!(mcu.sim.findings().len(), 1);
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
fn a_chip_that_the_core_does_not_fit_is_refused() {
    let config = mcu::Config::new(super::Config::new(0));
    let mut builder = Builder::new("TEST", config, 1_000_000);
    builder.memory("flash", FLASH, 0x1000, false, 0xFF);
    assert_eq!(refused(builder), "the core starts at 0x00000000, where there is no memory");
    let mut builder = plain();
    builder.second_core(SecondCore::default());
    assert_eq!(refused(builder), "a second core is not modelled for an ESP-RISC-V CPU");
    let mut builder = plain();
    let hearer = builder.unmapped("HEARER", Async::new(SlowRegs, answer_slowly));
    builder.hears_core(hearer);
    let why = "a peripheral hears the core, but an ESP-RISC-V CPU tells it nothing";
    assert_eq!(refused(builder), why);
}

/// ESP32-C3 TRM 1.4 section 17.4.2: a reset of the CPU resets
/// ASSIST_DEBUG_CORE_0_RCD_EN_REG, and leaves the PC that the other register
/// has recorded. That needs both bits.
#[test]
fn the_pc_at_a_reset_of_the_cpu_is_kept() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
            lui s0, 0x600CE
            lw a1, 0x44(s0)
            lw a2, 0x48(s0)
            bnez a2, stop
            li t0, 3
            sw t0, 0x44(s0)
            li t1, 0x60003000
            sw zero, 0(t1)
        here:
            j here
            .org 0x40
        stop:
            j stop
        "
    ));
    mcu.run(100).unwrap();
    assert_eq!(mcu.cpu.x(A1), 0, "the enable is reset");
    // The store that resets the CPU, or the jump after it.
    let pc = mcu.cpu.x(A2);
    assert!((FLASH + 0x1C..=FLASH + 0x24).contains(&pc), "{pc:#x}");
    // A reset of the chip clears it, and so the program starts over.
    mcu.reset(Reset::External).unwrap();
    mcu.run(8).unwrap();
    assert_eq!(mcu.cpu.x(A2), 0);
}

/// "Only when ASSIST_DEBUG_CORE_0_RCD_PDEBUGEN is 1, the PC signal is valid,
/// otherwise, it is always 0", and only with RECORDEN does the register follow
/// it. ESP32-C3 TRM 1.4 section 17.4.2.
#[test]
fn the_pc_log_follows_the_pc_only_while_it_is_enabled() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
            lui s0, 0x600CE
            li t0, 3
            sw t0, 0x44(s0)
            lw a1, 0x48(s0)
            li t0, 1
            sw t0, 0x44(s0)
            lw a2, 0x48(s0)
            j .
        "
    ));
    mcu.run(30).unwrap();
    assert_eq!((mcu.cpu.x(A1), mcu.cpu.x(A2)), (FLASH + 0xC, 0));
}

/// ESP32-C3 TRM 1.4 section 17.3.2: "When the stack pointer exceeds the minimum
/// or maximum threshold, Debug Assistant will record the PC pointer and
/// generate an interrupt." Its source is 54 (table 8.3-1).
#[test]
fn an_sp_out_of_its_bounds_requests_an_interrupt() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
            lui s0, 0x600CE
            lui s1, 0x600C2
            li sp, 0x200
            li t0, 0x100
            sw t0, 0x38(s0)
            li t0, 0x200
            sw t0, 0x3C(s0)
            li t0, 0x300
            sw t0, 0x08(s0)
            sw t0, 0x00(s0)
            addi sp, sp, -0x100
            lw a1, 0x04(s0)
            j lower
            .org 0x40
        lower:
            addi sp, sp, -1
            lw a2, 0x04(s0)
            lw a3, 0x40(s0)
            lw a4, 0xFC(s1)
            addi sp, sp, 1
            sw t0, 0x0C(s0)
            lw a5, 0x04(s0)
            li sp, 0x201
            lw a6, 0x04(s0)
            j .
        "
    ));
    mcu.run(100).unwrap();
    let read = [A1, A2, A3, A4, A5, A6].map(|n| mcu.cpu.x(n));
    // The bounds themselves are in them.
    assert_eq!(read, [0, 1 << 8, FLASH + 0x40, 1 << (54 - 32), 0, 1 << 9]);
}

/// Registers 17.1 and 17.3 of the ESP32-C3 TRM 1.4: a bit for each bound
/// enables its monitor, and another its interrupt.
#[test]
fn a_monitor_of_the_sp_is_off_until_it_is_enabled() {
    let (mut mcu, _) = chip_with_matrix(asm!(
        "
            lui s0, 0x600CE
            lui s1, 0x600C2
            li sp, 0x200
            li t0, 0x300
            sw t0, 0x38(s0)
            lw a1, 0x04(s0)
            li t0, 0x200
            sw t0, 0x00(s0)
            lw a2, 0x04(s0)
            li t0, 0x100
            sw t0, 0x00(s0)
            nop
            lw a3, 0x04(s0)
            lw a4, 0xFC(s1)
            j .
        "
    ));
    mcu.run(100).unwrap();
    assert_eq!([A1, A2, A3, A4].map(|n| mcu.cpu.x(n)), [0, 0, 1 << 8, 0]);
}

/// The monitors of memory regions have no model.
#[test]
fn a_monitor_of_a_memory_region_is_a_fault() {
    let (mut mcu, _) = chip_with_matrix(asm!("lui s0, 0x600CE\nli t0, 1\nsw t0, 0(s0)\nj ."));
    let what = "a monitor of ASSIST_DEBUG other than those of the SP";
    assert_eq!(mcu.run(100), Err(in_u1(ComponentFault::Unmodelled { what })));
}
